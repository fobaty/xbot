//! STM32F103 EEPROM emulation, ported 1:1 from `Src/eeprom.c`.
//!
//! The C library treats two flash pages as a wear-levelled key/value store.
//! Every entry is four bytes, `value` then `virtual_address`, and the pages
//! alternate as one fills up. This port keeps the same addresses, the same
//! halfword layout and the same state machine, so an image written by the C
//! firmware is read by the Rust firmware and vice versa.
//!
//! # Upstream layout quirks reproduced here
//!
//! `Inc/eeprom.h` was copied from a 1 KiB-page project while this build
//! defines `STM32F103xE` (`FLASH_PAGE_SIZE = 0x800`). As a result the three
//! "Page 1" addresses in the header disagree:
//!
//! * the page header lives at `PAGE1_BASE_ADDRESS` = `0x0802_0000`;
//! * [`ee_read_variable`] and the write scanner use
//!   `EEPROM_START_ADDRESS + PAGE1 * PAGE_SIZE` = `0x0803_0000`;
//! * [`ee_page_transfer`] erases `PAGE1_ID` = `0x0801_8000`.
//!
//! [`ee_verify_page_fully_erased`] also always bounds its scan by
//! `PAGE0_END_ADDRESS`, so every check of Page 1 reports "erased" without
//! reading anything. These are properties of the pinned C firmware, not
//! transcription mistakes. The tests pin them so a later "cleanup" is a
//! deliberate decision instead of an accident.
//!
//! Decision: keep the C behaviour exactly. This is tracked as a known
//! upstream defect in `PORT_PLAN.md`, section "Known upstream defects kept
//! 1:1"; revisit it before relying on `saveConfig` for calibration.

/// `FLASH_PAGE_SIZE` for `STM32F103xE`, the density this firmware builds for.
pub const PAGE_SIZE: u32 = 0x800;

/// `EEPROM_START_ADDRESS` = `ADDR_FLASH_PAGE_64`.
pub const EEPROM_START_ADDRESS: u32 = 0x0801_0000;
pub const PAGE0_BASE_ADDRESS: u32 = EEPROM_START_ADDRESS;
pub const PAGE0_END_ADDRESS: u32 = EEPROM_START_ADDRESS + PAGE_SIZE - 1;
pub const PAGE0_ID: u32 = 0x0801_0000;

/// `PAGE1_BASE_ADDRESS` = `EEPROM_START_ADDRESS + 0x10000`.
pub const PAGE1_BASE_ADDRESS: u32 = EEPROM_START_ADDRESS + 0x1_0000;
pub const PAGE1_END_ADDRESS: u32 = PAGE1_BASE_ADDRESS + PAGE_SIZE - 1;
/// `PAGE1_ID` = `ADDR_FLASH_PAGE_96`.
pub const PAGE1_ID: u32 = 0x0801_8000;

/// Page selector values used by `EE_FindValidPage` and the address math.
pub const PAGE0: u16 = 0x0000;
pub const PAGE1: u16 = 0x0040;
pub const NO_VALID_PAGE: u16 = 0x00AB;

/// Page status halfwords.
pub const ERASED: u16 = 0xFFFF;
pub const RECEIVE_DATA: u16 = 0xEEEE;
pub const VALID_PAGE: u16 = 0x0000;

/// `EE_FindValidPage` operations.
pub const READ_FROM_VALID_PAGE: u8 = 0x00;
pub const WRITE_IN_VALID_PAGE: u8 = 0x01;

/// `EE_VerifyPageFullWriteVariable` result when no free slot is left.
pub const PAGE_FULL: u16 = 0x80;

/// `NB_OF_VAR`.
pub const NB_OF_VAR: usize = 0x13;

/// `VirtAddVarTab` for the non-hoverboard build.
pub const VIRT_ADD_VAR_TAB: [u16; NB_OF_VAR] = [
    1000, 1001, 1002, 1003, 1004, 1005, 1006, 1007, 1008, 1009, 1010, 1011, 1012, 1013, 1014, 1015,
    1016, 1017, 1018,
];

/// `HAL_StatusTypeDef` values returned by the flash operations.
pub const HAL_OK: u16 = 0;
pub const HAL_ERROR: u16 = 1;
pub const HAL_BUSY: u16 = 2;
pub const HAL_TIMEOUT: u16 = 3;

/// Result of [`ee_read_variable`], mirroring the C return status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EeRead {
    /// Status `0`: the variable was found and carries its last value.
    Found(u16),
    /// Status `1`: no entry for this virtual address.
    NotFound,
    /// Status [`NO_VALID_PAGE`]: neither page carries a valid header.
    NoValidPage,
}

/// Raw flash access used by the emulation.
///
/// Addresses are absolute, exactly as in the C code, so a backend can be a
/// memory-mapped peripheral, a RAM model, or a test double. Each method
/// returns a `HAL_StatusTypeDef`-style code.
pub trait Flash {
    fn read_u16(&self, address: u32) -> u16;
    fn read_u32(&self, address: u32) -> u32;
    fn program_halfword(&mut self, address: u32, value: u16) -> u16;
    fn erase_page(&mut self, page_address: u32) -> u16;
}

/// `EE_VerifyPageFullyErased`.
///
/// The C loop compares against `PAGE0_END_ADDRESS` for every argument, so a
/// call with `PAGE1_BASE_ADDRESS` returns 1 without touching flash. Kept
/// as-is; see the module documentation.
fn ee_verify_page_fully_erased<F: Flash>(flash: &F, mut address: u32) -> u16 {
    let mut readstatus = 1;
    while address <= PAGE0_END_ADDRESS {
        if flash.read_u16(address) != ERASED {
            readstatus = 0;
            break;
        }
        address += 4;
    }
    readstatus
}

fn erase_page0_if_needed<F: Flash>(flash: &mut F) -> u16 {
    if ee_verify_page_fully_erased(flash, PAGE0_BASE_ADDRESS) == 0 {
        flash.erase_page(PAGE0_ID)
    } else {
        HAL_OK
    }
}

fn erase_page1_if_needed<F: Flash>(flash: &mut F) -> u16 {
    if ee_verify_page_fully_erased(flash, PAGE1_BASE_ADDRESS) == 0 {
        flash.erase_page(PAGE1_ID)
    } else {
        HAL_OK
    }
}

/// `EE_FindValidPage`.
fn ee_find_valid_page<F: Flash>(flash: &F, operation: u8) -> u16 {
    let pagestatus0 = flash.read_u16(PAGE0_BASE_ADDRESS);
    let pagestatus1 = flash.read_u16(PAGE1_BASE_ADDRESS);

    match operation {
        WRITE_IN_VALID_PAGE => {
            if pagestatus1 == VALID_PAGE {
                if pagestatus0 == RECEIVE_DATA {
                    PAGE0
                } else {
                    PAGE1
                }
            } else if pagestatus0 == VALID_PAGE {
                if pagestatus1 == RECEIVE_DATA {
                    PAGE1
                } else {
                    PAGE0
                }
            } else {
                NO_VALID_PAGE
            }
        }
        READ_FROM_VALID_PAGE => {
            if pagestatus0 == VALID_PAGE {
                PAGE0
            } else if pagestatus1 == VALID_PAGE {
                PAGE1
            } else {
                NO_VALID_PAGE
            }
        }
        _ => PAGE0,
    }
}

/// `EE_Format`: erase both pages and mark Page 0 valid.
fn ee_format<F: Flash>(flash: &mut F) -> u16 {
    let status = erase_page0_if_needed(flash);
    if status != HAL_OK {
        return status;
    }

    let status = flash.program_halfword(PAGE0_BASE_ADDRESS, VALID_PAGE);
    if status != HAL_OK {
        return status;
    }

    erase_page1_if_needed(flash)
}

/// `EE_VerifyPageFullWriteVariable`: append one entry to the write page.
fn ee_verify_page_full_write_variable<F: Flash>(
    flash: &mut F,
    virt_address: u16,
    data: u16,
) -> u16 {
    let validpage = ee_find_valid_page(flash, WRITE_IN_VALID_PAGE);
    if validpage == NO_VALID_PAGE {
        return NO_VALID_PAGE;
    }

    let mut address = EEPROM_START_ADDRESS + u32::from(validpage) * PAGE_SIZE;
    let pageendaddress = (EEPROM_START_ADDRESS - 1) + (u32::from(validpage) + 1) * PAGE_SIZE;

    while address < pageendaddress {
        if flash.read_u32(address) == 0xFFFF_FFFF {
            let status = flash.program_halfword(address, data);
            if status != HAL_OK {
                return status;
            }
            return flash.program_halfword(address + 2, virt_address);
        }
        address += 4;
    }

    PAGE_FULL
}

/// `EE_ReadVariable`: scan the valid page backwards for the last entry.
pub fn ee_read_variable<F: Flash>(flash: &F, virt_address: u16) -> EeRead {
    let validpage = ee_find_valid_page(flash, READ_FROM_VALID_PAGE);
    if validpage == NO_VALID_PAGE {
        return EeRead::NoValidPage;
    }

    let page_start_address = EEPROM_START_ADDRESS + u32::from(validpage) * PAGE_SIZE;
    let mut address = (EEPROM_START_ADDRESS - 2) + (u32::from(validpage) + 1) * PAGE_SIZE;

    while address > page_start_address + 2 {
        if flash.read_u16(address) == virt_address {
            return EeRead::Found(flash.read_u16(address - 2));
        }
        address -= 4;
    }

    EeRead::NotFound
}

/// `EE_PageTransfer`: move the live entries to the other page.
fn ee_page_transfer<F: Flash>(flash: &mut F, virt_address: u16, data: u16) -> u16 {
    let validpage = ee_find_valid_page(flash, READ_FROM_VALID_PAGE);
    let (new_page_address, old_page_id) = match validpage {
        PAGE1 => (PAGE0_BASE_ADDRESS, PAGE1_ID),
        PAGE0 => (PAGE1_BASE_ADDRESS, PAGE0_ID),
        _ => return NO_VALID_PAGE,
    };

    let status = flash.program_halfword(new_page_address, RECEIVE_DATA);
    if status != HAL_OK {
        return status;
    }

    let status = ee_verify_page_full_write_variable(flash, virt_address, data);
    if status != HAL_OK {
        return status;
    }

    for &virt in VIRT_ADD_VAR_TAB.iter() {
        if virt == virt_address {
            continue;
        }
        let data = match ee_read_variable(flash, virt) {
            EeRead::NotFound => continue,
            EeRead::Found(value) => value,
            // The C condition is `readstatus != 0x1`, so NO_VALID_PAGE also
            // falls through with the stale global `DataVar`. A transfer always
            // starts from a valid page, so this arm is unreachable in
            // practice; zero keeps it deterministic.
            EeRead::NoValidPage => 0,
        };
        let status = ee_verify_page_full_write_variable(flash, virt, data);
        if status != HAL_OK {
            return status;
        }
    }

    let status = flash.erase_page(old_page_id);
    if status != HAL_OK {
        return status;
    }

    flash.program_halfword(new_page_address, VALID_PAGE)
}

/// `EE_WriteVariable`: append, transferring the page when it is full.
pub fn ee_write_variable<F: Flash>(flash: &mut F, virt_address: u16, data: u16) -> u16 {
    let status = ee_verify_page_full_write_variable(flash, virt_address, data);
    if status == PAGE_FULL {
        ee_page_transfer(flash, virt_address, data)
    } else {
        status
    }
}

/// `EE_Init`: restore the two pages to a known good state.
pub fn ee_init<F: Flash>(flash: &mut F) -> u16 {
    let pagestatus0 = flash.read_u16(PAGE0_BASE_ADDRESS);
    let pagestatus1 = flash.read_u16(PAGE1_BASE_ADDRESS);

    match pagestatus0 {
        ERASED => match pagestatus1 {
            VALID_PAGE => erase_page0_if_needed(flash),
            RECEIVE_DATA => {
                let status = erase_page0_if_needed(flash);
                if status != HAL_OK {
                    return status;
                }
                flash.program_halfword(PAGE1_BASE_ADDRESS, VALID_PAGE)
            }
            _ => ee_format(flash),
        },
        RECEIVE_DATA => match pagestatus1 {
            VALID_PAGE => transfer_page1_to_page0(flash),
            ERASED => {
                let status = erase_page1_if_needed(flash);
                if status != HAL_OK {
                    return status;
                }
                flash.program_halfword(PAGE0_BASE_ADDRESS, VALID_PAGE)
            }
            _ => ee_format(flash),
        },
        VALID_PAGE => match pagestatus1 {
            VALID_PAGE => ee_format(flash),
            ERASED => erase_page1_if_needed(flash),
            _ => transfer_page0_to_page1(flash),
        },
        _ => ee_format(flash),
    }
}

/// `EE_Init` case `RECEIVE_DATA`/`VALID_PAGE`: finish a Page 1 → Page 0 move.
fn transfer_page1_to_page0<F: Flash>(flash: &mut F) -> u16 {
    let mut x: i32 = -1;
    for (varidx, &virt) in VIRT_ADD_VAR_TAB.iter().enumerate() {
        // The C code inspects the first written entry of the receiving page to
        // skip it. For Page 1 that probe reads the header page (see module
        // docs), so it normally stays 0xFFFF and every entry is copied.
        if flash.read_u16(PAGE0_BASE_ADDRESS + 6) == virt {
            x = varidx as i32;
        }
        if varidx as i32 != x {
            let data = match ee_read_variable(flash, virt) {
                EeRead::NotFound => continue,
                EeRead::Found(value) => value,
                EeRead::NoValidPage => 0,
            };
            let status = ee_verify_page_full_write_variable(flash, virt, data);
            if status != HAL_OK {
                return status;
            }
        }
    }

    let status = flash.program_halfword(PAGE0_BASE_ADDRESS, VALID_PAGE);
    if status != HAL_OK {
        return status;
    }

    erase_page1_if_needed(flash)
}

/// `EE_Init` case `VALID_PAGE`/`RECEIVE_DATA`: finish a Page 0 → Page 1 move.
fn transfer_page0_to_page1<F: Flash>(flash: &mut F) -> u16 {
    let mut x: i32 = -1;
    for (varidx, &virt) in VIRT_ADD_VAR_TAB.iter().enumerate() {
        if flash.read_u16(PAGE1_BASE_ADDRESS + 6) == virt {
            x = varidx as i32;
        }
        if varidx as i32 != x {
            let data = match ee_read_variable(flash, virt) {
                EeRead::NotFound => continue,
                EeRead::Found(value) => value,
                EeRead::NoValidPage => 0,
            };
            let status = ee_verify_page_full_write_variable(flash, virt, data);
            if status != HAL_OK {
                return status;
            }
        }
    }

    let status = flash.program_halfword(PAGE1_BASE_ADDRESS, VALID_PAGE);
    if status != HAL_OK {
        return status;
    }

    erase_page0_if_needed(flash)
}

/// RAM-backed flash used by the host tests of this module and `persist`.
#[cfg(test)]
pub(crate) mod test_support {
    use super::{Flash, HAL_ERROR, HAL_OK, PAGE_SIZE};

    /// Address range the emulation touches, from Page 0 through the Page 1
    /// data page at `0x0803_0000`.
    const BASE: u32 = 0x0801_0000;
    const SPAN: usize = 0x2_0800;

    pub(crate) struct RamFlash {
        data: std::vec::Vec<u8>,
    }

    impl RamFlash {
        pub(crate) fn new() -> Self {
            Self {
                data: std::vec![0xFF; SPAN],
            }
        }

        fn offset(address: u32) -> usize {
            assert!(
                address >= BASE && address < BASE + SPAN as u32,
                "address {address:#010X} outside the modelled flash"
            );
            (address - BASE) as usize
        }

        pub(crate) fn program_raw(&mut self, address: u32, value: u16) {
            let offset = Self::offset(address);
            self.data[offset..offset + 2].copy_from_slice(&value.to_le_bytes());
        }
    }

    impl Flash for RamFlash {
        fn read_u16(&self, address: u32) -> u16 {
            let offset = Self::offset(address);
            u16::from_le_bytes([self.data[offset], self.data[offset + 1]])
        }

        fn read_u32(&self, address: u32) -> u32 {
            let offset = Self::offset(address);
            u32::from_le_bytes([
                self.data[offset],
                self.data[offset + 1],
                self.data[offset + 2],
                self.data[offset + 3],
            ])
        }

        fn program_halfword(&mut self, address: u32, value: u16) -> u16 {
            let offset = Self::offset(address);
            let old = u16::from_le_bytes([self.data[offset], self.data[offset + 1]]);
            // NOR flash can only clear bits.
            if value & old != value {
                return HAL_ERROR;
            }
            self.data[offset..offset + 2].copy_from_slice(&value.to_le_bytes());
            HAL_OK
        }

        fn erase_page(&mut self, page_address: u32) -> u16 {
            let offset = Self::offset(page_address);
            let end = offset + PAGE_SIZE as usize;
            if end > SPAN {
                return HAL_ERROR;
            }
            self.data[offset..end].fill(0xFF);
            HAL_OK
        }
    }
}

#[cfg(test)]
mod tests {
    use super::test_support::RamFlash;
    use super::*;

    fn formatted_flash() -> RamFlash {
        let mut flash = RamFlash::new();
        assert_eq!(ee_init(&mut flash), HAL_OK);
        flash
    }

    #[test]
    fn layout_matches_the_c_header() {
        assert_eq!(PAGE_SIZE, 0x800);
        assert_eq!(PAGE0_BASE_ADDRESS, 0x0801_0000);
        assert_eq!(PAGE0_END_ADDRESS, 0x0801_07FF);
        assert_eq!(PAGE1_BASE_ADDRESS, 0x0802_0000);
        assert_eq!(PAGE1_END_ADDRESS, 0x0802_07FF);
        assert_eq!(PAGE1_ID, 0x0801_8000);
        assert_eq!(NB_OF_VAR, 19);
        assert_eq!(VIRT_ADD_VAR_TAB[0], 1000);
        assert_eq!(VIRT_ADD_VAR_TAB[18], 1018);
    }

    #[test]
    fn virgin_flash_formats_page0_only() {
        let flash = formatted_flash();
        assert_eq!(flash.read_u16(PAGE0_BASE_ADDRESS), VALID_PAGE);
        // The C bound bug makes the Page 1 erase check a no-op.
        assert_eq!(flash.read_u16(PAGE1_BASE_ADDRESS), ERASED);
        assert_eq!(ee_read_variable(&flash, 1000), EeRead::NotFound);
    }

    #[test]
    fn write_then_read_round_trips() {
        let mut flash = formatted_flash();

        assert_eq!(ee_write_variable(&mut flash, 1000, 0x1002), HAL_OK);
        assert_eq!(ee_read_variable(&flash, 1000), EeRead::Found(0x1002));
        assert_eq!(ee_read_variable(&flash, 1001), EeRead::NotFound);

        // The entry is `value` at base+4 and `virtual_address` at base+6.
        assert_eq!(flash.read_u16(PAGE0_BASE_ADDRESS + 4), 0x1002);
        assert_eq!(flash.read_u16(PAGE0_BASE_ADDRESS + 6), 1000);
    }

    #[test]
    fn latest_value_wins() {
        let mut flash = formatted_flash();
        for value in 0..10u16 {
            assert_eq!(ee_write_variable(&mut flash, 1007, value), HAL_OK);
        }
        assert_eq!(ee_read_variable(&flash, 1007), EeRead::Found(9));
    }

    #[test]
    fn no_valid_page_is_reported() {
        let mut flash = RamFlash::new();
        assert_eq!(
            ee_read_variable(&flash, 1000),
            EeRead::NoValidPage,
            "both pages erased"
        );
        assert_eq!(ee_write_variable(&mut flash, 1000, 1), NO_VALID_PAGE);
    }

    #[test]
    fn page0_full_transfers_to_page1_and_drops_the_triggering_value() {
        let mut flash = formatted_flash();

        // Page 0 has 512 four-byte slots; slot 0 holds the header.
        assert_eq!(ee_write_variable(&mut flash, 1000, 0x1234), HAL_OK);
        for value in 0..510u16 {
            assert_eq!(ee_write_variable(&mut flash, 1001, value), HAL_OK);
        }
        // This write finds the page full and starts the transfer. It lands in
        // slot 0 of the Page 1 data page, which EE_ReadVariable never scans.
        assert_eq!(ee_write_variable(&mut flash, 1001, 0xFFFF), HAL_OK);

        assert_eq!(flash.read_u16(PAGE0_BASE_ADDRESS), ERASED);
        assert_eq!(flash.read_u16(PAGE1_BASE_ADDRESS), VALID_PAGE);
        assert_eq!(ee_read_variable(&flash, 1000), EeRead::Found(0x1234));
        assert_eq!(
            ee_read_variable(&flash, 1001),
            EeRead::NotFound,
            "the first entry of the Page 1 data page is skipped by the read loop"
        );
    }

    #[test]
    fn page1_to_page0_transfer_leaves_page1_valid() {
        // Build the state left by a Page 1 transfer: Page 1 valid with one
        // entry in its data page, Page 0 marked as receiving. The entry sits
        // in slot 1 because slot 0 is the one EE_ReadVariable skips.
        let mut flash = RamFlash::new();
        flash.program_raw(PAGE1_BASE_ADDRESS, VALID_PAGE);
        flash.program_raw(0x0803_0004, 0x1234);
        flash.program_raw(0x0803_0006, 1000);
        flash.program_raw(PAGE0_BASE_ADDRESS, RECEIVE_DATA);

        assert_eq!(ee_init(&mut flash), HAL_OK);

        assert_eq!(flash.read_u16(PAGE0_BASE_ADDRESS), VALID_PAGE);
        assert_eq!(
            flash.read_u16(PAGE1_BASE_ADDRESS),
            VALID_PAGE,
            "EE_PageTransfer erases PAGE1_ID, not the Page 1 header"
        );
        assert_eq!(ee_read_variable(&flash, 1000), EeRead::Found(0x1234));
    }

    #[test]
    fn two_valid_pages_are_reformatted_and_lose_the_data() {
        let mut flash = RamFlash::new();
        flash.program_raw(PAGE0_BASE_ADDRESS, VALID_PAGE);
        flash.program_raw(PAGE0_BASE_ADDRESS + 4, 0x1234);
        flash.program_raw(PAGE0_BASE_ADDRESS + 6, 1000);
        flash.program_raw(PAGE1_BASE_ADDRESS, VALID_PAGE);

        assert_eq!(ee_init(&mut flash), HAL_OK);

        // Format erases Page 0 but not Page 1 (bound bug), so both stay valid.
        assert_eq!(flash.read_u16(PAGE0_BASE_ADDRESS), VALID_PAGE);
        assert_eq!(flash.read_u16(PAGE1_BASE_ADDRESS), VALID_PAGE);
        assert_eq!(ee_read_variable(&flash, 1000), EeRead::NotFound);
    }

    #[test]
    fn page0_receive_with_page1_valid_is_recovered() {
        let mut flash = RamFlash::new();
        flash.program_raw(PAGE0_BASE_ADDRESS, RECEIVE_DATA);
        flash.program_raw(PAGE1_BASE_ADDRESS, VALID_PAGE);
        flash.program_raw(0x0803_0004, 0x2222);
        flash.program_raw(0x0803_0006, 1001);

        assert_eq!(ee_init(&mut flash), HAL_OK);

        assert_eq!(flash.read_u16(PAGE0_BASE_ADDRESS), VALID_PAGE);
        assert_eq!(ee_read_variable(&flash, 1001), EeRead::Found(0x2222));
    }

    #[test]
    fn page0_valid_with_page1_receive_is_recovered() {
        let mut flash = RamFlash::new();
        flash.program_raw(PAGE0_BASE_ADDRESS, VALID_PAGE);
        flash.program_raw(PAGE0_BASE_ADDRESS + 4, 0x1111);
        flash.program_raw(PAGE0_BASE_ADDRESS + 6, 1001);

        flash.program_raw(PAGE0_BASE_ADDRESS + 8, 0x3333);
        flash.program_raw(PAGE0_BASE_ADDRESS + 10, 1002);
        flash.program_raw(PAGE1_BASE_ADDRESS, RECEIVE_DATA);

        assert_eq!(ee_init(&mut flash), HAL_OK);

        assert_eq!(flash.read_u16(PAGE0_BASE_ADDRESS), ERASED);
        assert_eq!(flash.read_u16(PAGE1_BASE_ADDRESS), VALID_PAGE);
        // 1001 is copied first and lands in the skipped Page 1 slot 0.
        assert_eq!(ee_read_variable(&flash, 1001), EeRead::NotFound);
        assert_eq!(ee_read_variable(&flash, 1002), EeRead::Found(0x3333));
    }

    #[test]
    fn page0_erased_with_page1_receive_marks_page1_valid() {
        let mut flash = RamFlash::new();
        flash.program_raw(PAGE0_BASE_ADDRESS, ERASED);
        flash.program_raw(PAGE1_BASE_ADDRESS, RECEIVE_DATA);

        assert_eq!(ee_init(&mut flash), HAL_OK);
        assert_eq!(flash.read_u16(PAGE1_BASE_ADDRESS), VALID_PAGE);
    }

    #[test]
    fn page0_erased_with_page1_valid_keeps_page1() {
        let mut flash = RamFlash::new();
        flash.program_raw(PAGE1_BASE_ADDRESS, VALID_PAGE);
        flash.program_raw(0x0803_0004, 0x4444);
        flash.program_raw(0x0803_0006, 1003);

        assert_eq!(ee_init(&mut flash), HAL_OK);
        assert_eq!(flash.read_u16(PAGE0_BASE_ADDRESS), ERASED);
        assert_eq!(flash.read_u16(PAGE1_BASE_ADDRESS), VALID_PAGE);
        assert_eq!(ee_read_variable(&flash, 1003), EeRead::Found(0x4444));
    }

    #[test]
    fn verify_page_fully_erased_ignores_the_page1_argument() {
        let mut flash = RamFlash::new();
        flash.program_raw(PAGE1_BASE_ADDRESS, 0x1234);

        assert_eq!(ee_verify_page_fully_erased(&flash, PAGE0_BASE_ADDRESS), 1);
        assert_eq!(
            ee_verify_page_fully_erased(&flash, PAGE1_BASE_ADDRESS),
            1,
            "the scan is bounded by PAGE0_END_ADDRESS"
        );

        flash.program_raw(PAGE0_BASE_ADDRESS + 4, 0x5678);
        assert_eq!(ee_verify_page_fully_erased(&flash, PAGE0_BASE_ADDRESS), 0);
    }

    #[test]
    fn programming_only_clears_bits() {
        let mut flash = formatted_flash();
        // The header is 0x0000, so 0xEEEE over it must fail on real NOR flash.
        assert_eq!(
            flash.program_halfword(PAGE0_BASE_ADDRESS, RECEIVE_DATA),
            HAL_ERROR
        );
        // Programming 0x0000 over 0xFFFF is a bit clear and must succeed.
        assert_eq!(
            flash.program_halfword(PAGE0_BASE_ADDRESS + 4, VALID_PAGE),
            HAL_OK
        );
    }
}

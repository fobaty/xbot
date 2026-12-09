//! Configuration persistence, ported from `Input_Init` and `saveConfig` in
//! `xbot-fork/Src/util.c`.
//!
//! The C firmware stores eleven halfwords for the active `VARIANT_USART`
//! build: a write key, the two motor limits and eight calibration fields per
//! input group. The virtual addresses come from [`VIRT_ADD_VAR_TAB`], so the
//! record layout is identical to the C image.
//!
//! The C loader leaves `readVal` untouched when a variable is missing, which
//! makes the result indeterminate. This port rejects the whole record instead
//! and lets the caller fall back to `config.h`; that is the only difference,
//! and it is documented here so it cannot be mistaken for an accidental one.

use crate::config;
use crate::eeprom::{ee_read_variable, ee_write_variable, EeRead, Flash, HAL_OK, VIRT_ADD_VAR_TAB};
use crate::input::InputState;

/// One input group as stored in flash: `typ`, `min`, `mid`, `max`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PersistedInput {
    pub typ: u8,
    pub min: i16,
    pub mid: i16,
    pub max: i16,
}

impl PersistedInput {
    const EMPTY: Self = Self {
        typ: 0,
        min: 0,
        mid: 0,
        max: 0,
    };

    /// Fields written by `saveConfig`.
    pub fn from_input(input: &crate::input::InputStruct) -> Self {
        Self {
            typ: input.typ,
            min: input.min,
            mid: input.mid,
            max: input.max,
        }
    }

    /// Fields restored by `Input_Init`; `typDef`, `raw`, `cmd` and `dband`
    /// keep their configured values.
    pub fn apply_to(self, input: &mut crate::input::InputStruct) {
        input.typ = self.typ;
        input.min = self.min;
        input.mid = self.mid;
        input.max = self.max;
    }
}

/// The persistent part of the robot configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PersistedConfig {
    pub i_max: i16,
    pub n_max: i16,
    pub input1: [PersistedInput; config::INPUTS_NR],
    pub input2: [PersistedInput; config::INPUTS_NR],
}

/// Motor limits restored from flash; the FOC controller consumes them once it
/// is ported.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MotorLimits {
    pub i_max: i16,
    pub n_max: i16,
}

const INPUT_GROUP_STRIDE: usize = 8;
const HEADER_VARIABLES: usize = 3;

const _: () = assert!(config::INPUTS_NR <= 2, "VirtAddVarTab holds two groups");

fn read_u16<F: Flash>(flash: &F, virt_address: u16) -> Option<u16> {
    match ee_read_variable(flash, virt_address) {
        EeRead::Found(value) => Some(value),
        EeRead::NotFound | EeRead::NoValidPage => None,
    }
}

fn read_i16<F: Flash>(flash: &F, virt_address: u16) -> Option<i16> {
    read_u16(flash, virt_address).map(|value| value as i16)
}

/// `EE_ReadVariable(VirtAddVarTab[n], &value)` with a checked result.
fn read_at<F: Flash>(flash: &F, index: usize) -> Option<u16> {
    read_u16(flash, VIRT_ADD_VAR_TAB[index])
}

/// The EEPROM branch of `Input_Init`.
///
/// Returns `None` when the write key is absent or the record is incomplete,
/// which is the C `else` branch: the caller then resolves the input types from
/// `config.h` with [`InputState::detect_types`].
pub fn load<F: Flash>(flash: &F) -> Option<PersistedConfig> {
    if read_at(flash, 0)? != config::FLASH_WRITE_KEY {
        return None;
    }

    let i_max = read_i16(flash, VIRT_ADD_VAR_TAB[1])?;
    let n_max = read_i16(flash, VIRT_ADD_VAR_TAB[2])?;

    let mut input1 = [PersistedInput::EMPTY; config::INPUTS_NR];
    let mut input2 = [PersistedInput::EMPTY; config::INPUTS_NR];

    for i in 0..config::INPUTS_NR {
        let base = HEADER_VARIABLES + INPUT_GROUP_STRIDE * i;
        input1[i] = PersistedInput {
            typ: read_at(flash, base)? as u8,
            min: read_i16(flash, VIRT_ADD_VAR_TAB[base + 1])?,
            mid: read_i16(flash, VIRT_ADD_VAR_TAB[base + 2])?,
            max: read_i16(flash, VIRT_ADD_VAR_TAB[base + 3])?,
        };
        input2[i] = PersistedInput {
            typ: read_at(flash, base + 4)? as u8,
            min: read_i16(flash, VIRT_ADD_VAR_TAB[base + 5])?,
            mid: read_i16(flash, VIRT_ADD_VAR_TAB[base + 6])?,
            max: read_i16(flash, VIRT_ADD_VAR_TAB[base + 7])?,
        };
    }

    Some(PersistedConfig {
        i_max,
        n_max,
        input1,
        input2,
    })
}

/// `Input_Init` EEPROM branch applied to the live input state.
pub fn load_into<F: Flash>(flash: &F, inputs: &mut InputState) -> Option<MotorLimits> {
    let stored = load(flash)?;

    for (input, saved) in inputs.input1.iter_mut().zip(stored.input1.iter()) {
        saved.apply_to(input);
    }
    for (input, saved) in inputs.input2.iter_mut().zip(stored.input2.iter()) {
        saved.apply_to(input);
    }

    Some(MotorLimits {
        i_max: stored.i_max,
        n_max: stored.n_max,
    })
}

fn write<F: Flash>(flash: &mut F, virt_address: u16, value: u16, status: &mut u16) {
    let result = ee_write_variable(flash, virt_address, value);
    if *status == HAL_OK {
        *status = result;
    }
}

/// `saveConfig`: write the key first, then limits and calibration.
///
/// Like the C function, every variable is attempted even after a flash error;
/// the first error is returned for diagnostics.
pub fn save<F: Flash>(flash: &mut F, stored: &PersistedConfig) -> u16 {
    let mut status = HAL_OK;

    write(
        flash,
        VIRT_ADD_VAR_TAB[0],
        config::FLASH_WRITE_KEY,
        &mut status,
    );
    write(flash, VIRT_ADD_VAR_TAB[1], stored.i_max as u16, &mut status);
    write(flash, VIRT_ADD_VAR_TAB[2], stored.n_max as u16, &mut status);

    for i in 0..config::INPUTS_NR {
        let base = HEADER_VARIABLES + INPUT_GROUP_STRIDE * i;
        write(
            flash,
            VIRT_ADD_VAR_TAB[base],
            u16::from(stored.input1[i].typ),
            &mut status,
        );
        write(
            flash,
            VIRT_ADD_VAR_TAB[base + 1],
            stored.input1[i].min as u16,
            &mut status,
        );
        write(
            flash,
            VIRT_ADD_VAR_TAB[base + 2],
            stored.input1[i].mid as u16,
            &mut status,
        );
        write(
            flash,
            VIRT_ADD_VAR_TAB[base + 3],
            stored.input1[i].max as u16,
            &mut status,
        );
        write(
            flash,
            VIRT_ADD_VAR_TAB[base + 4],
            u16::from(stored.input2[i].typ),
            &mut status,
        );
        write(
            flash,
            VIRT_ADD_VAR_TAB[base + 5],
            stored.input2[i].min as u16,
            &mut status,
        );
        write(
            flash,
            VIRT_ADD_VAR_TAB[base + 6],
            stored.input2[i].mid as u16,
            &mut status,
        );
        write(
            flash,
            VIRT_ADD_VAR_TAB[base + 7],
            stored.input2[i].max as u16,
            &mut status,
        );
    }

    status
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::eeprom::{ee_init, ee_read_variable, test_support::RamFlash, EeRead};

    fn formatted_flash() -> RamFlash {
        let mut flash = RamFlash::new();
        assert_eq!(ee_init(&mut flash), HAL_OK);
        flash
    }

    fn sample() -> PersistedConfig {
        PersistedConfig {
            i_max: 10,
            n_max: 400,
            input1: [PersistedInput {
                typ: 2,
                min: -1000,
                mid: 0,
                max: 1000,
            }],
            input2: [PersistedInput {
                typ: 1,
                min: 100,
                mid: 500,
                max: 900,
            }],
        }
    }

    #[test]
    fn virgin_flash_has_no_record() {
        let flash = formatted_flash();
        assert_eq!(load(&flash), None);
    }

    #[test]
    fn round_trip_matches_save_config() {
        let mut flash = formatted_flash();
        let stored = sample();

        assert_eq!(save(&mut flash, &stored), HAL_OK);
        assert_eq!(load(&flash), Some(stored));
    }

    #[test]
    fn record_uses_the_c_virtual_addresses() {
        let mut flash = formatted_flash();
        let stored = sample();
        assert_eq!(save(&mut flash, &stored), HAL_OK);

        let expected: [(u16, u16); 11] = [
            (1000, config::FLASH_WRITE_KEY),
            (1001, 10),
            (1002, 400),
            (1003, 2),
            (1004, (-1000i16) as u16),
            (1005, 0),
            (1006, 1000),
            (1007, 1),
            (1008, 100),
            (1009, 500),
            (1010, 900),
        ];
        for (virt, value) in expected {
            assert_eq!(
                ee_read_variable(&flash, virt),
                EeRead::Found(value),
                "virtual address {virt}"
            );
        }

        // The second input group is not written with INPUTS_NR == 1.
        for virt in 1011..=1018 {
            assert_eq!(ee_read_variable(&flash, virt), EeRead::NotFound);
        }
    }

    #[test]
    fn wrong_key_falls_back_to_config_h() {
        let mut flash = formatted_flash();
        assert_eq!(
            ee_write_variable(&mut flash, VIRT_ADD_VAR_TAB[0], 0x1001),
            HAL_OK
        );
        assert_eq!(load(&flash), None);
    }

    #[test]
    fn incomplete_record_falls_back_to_config_h() {
        let mut flash = formatted_flash();
        assert_eq!(
            ee_write_variable(&mut flash, VIRT_ADD_VAR_TAB[0], config::FLASH_WRITE_KEY),
            HAL_OK
        );
        assert_eq!(load(&flash), None);
    }

    #[test]
    fn signed_fields_round_trip() {
        let mut flash = formatted_flash();
        let stored = PersistedConfig {
            i_max: -1,
            n_max: -32768,
            input1: [PersistedInput {
                typ: 3,
                min: -1,
                mid: -2,
                max: -3,
            }],
            input2: [PersistedInput {
                typ: 0,
                min: i16::MIN,
                mid: i16::MAX,
                max: -1000,
            }],
        };

        assert_eq!(save(&mut flash, &stored), HAL_OK);
        assert_eq!(load(&flash), Some(stored));
    }

    #[test]
    fn load_into_restores_only_the_calibration_fields() {
        let mut flash = formatted_flash();
        let stored = sample();
        assert_eq!(save(&mut flash, &stored), HAL_OK);

        let mut inputs = InputState::new();
        let limits = load_into(&flash, &mut inputs).expect("record present");

        assert_eq!(
            limits,
            MotorLimits {
                i_max: 10,
                n_max: 400
            }
        );
        assert_eq!(inputs.input1[0].typ, 2);
        assert_eq!(
            (
                inputs.input1[0].min,
                inputs.input1[0].mid,
                inputs.input1[0].max
            ),
            (-1000, 0, 1000)
        );
        assert_eq!(inputs.input2[0].typ, 1);
        assert_eq!(
            (
                inputs.input2[0].min,
                inputs.input2[0].mid,
                inputs.input2[0].max
            ),
            (100, 500, 900)
        );

        // Not part of the stored record.
        assert_eq!(inputs.input1[0].typ_def, crate::input::TYPE_AUTO_DETECT);
        assert_eq!(inputs.input1[0].dband, 0);
        assert_eq!((inputs.input1[0].raw, inputs.input1[0].cmd), (0, 0));
    }

    #[test]
    fn absent_record_leaves_the_inputs_untouched() {
        let flash = formatted_flash();
        let mut inputs = InputState::new();
        let before = inputs;

        assert_eq!(load_into(&flash, &mut inputs), None);
        assert_eq!(inputs, before);
    }

    #[test]
    fn save_reports_flash_errors() {
        // Neither page carries a valid header, so every write fails the same
        // way as the C `EE_WriteVariable` returning NO_VALID_PAGE.
        let mut flash = RamFlash::new();
        assert_eq!(save(&mut flash, &sample()), crate::eeprom::NO_VALID_PAGE);
    }
}

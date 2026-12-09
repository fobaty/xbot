# Wrapper for the r-foc build and verification commands. Cargo stays the source
# of truth; this only makes the bench sequence a single short command.

TARGET  := thumbv7m-none-eabi
ELF     := target/$(TARGET)/release/r-foc-fw
BIN     := $(ELF).bin

.PHONY: all build bin size test clippy fmt clean

all: bin

build:
	cargo build --release --target $(TARGET) -p r-foc-fw

bin: build
	arm-none-eabi-objcopy -O binary $(ELF) $(BIN)

size: bin
	arm-none-eabi-size $(ELF)
	shasum -a 256 $(BIN)

test:
	cargo test -p r-foc-core

clippy:
	cargo clippy --target $(TARGET) -p r-foc-fw -- -D warnings

fmt:
	cargo fmt --all -- --check

clean:
	cargo clean

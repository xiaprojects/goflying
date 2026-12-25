---
name: goflying-sensor-driver
description: How to add or change an I2C sensor driver in goflying (mpu9250, icm20948, bmp280/BME280, and new Bosch parts such as BMI270/BME680) and test it without hardware on a fake embd.I2CBus. Covers the constructor and read-goroutine pattern, I2C address selection, register read-modify-write hazards, calibration JSON compatibility, never panicking on bus errors, and the fake-bus test recipes (address recording, scripted registers, CloseMPU). Use whenever a task touches a driver package, a register constant, MPUData/BMPData, a calibration file, or asks to support a new sensor.
---

# Sensor drivers in goflying

## Shape (keep new drivers parallel to `mpu9250.go` / `bmp280.go`)

- `NewXXX(i2cbus *embd.I2CBus, …) (*XXX, error)` keeps its signature. A variant with an address
  is `NewXXXAt(i2cbus, address byte, …)`, and `NewXXX` calls it with the default address (#5).
  The struct stores `address`, and an `addr()` helper maps 0 to the default, so struct literals
  in tests keep working.
- **Every** bus call goes through `mpu.addr()`: `i2cWrite`, `i2cRead`, `i2cRead2`, `memWrite`.
  Grep the package for the default address constant to make sure none is left.
- `start()` makes the channels (unexported send side `cC`/`cAvg`/`cBuf`, exported receive-only
  `C`/`CAvg`/`CBuf`, and `cClose`), then runs `go readSensors()`, which pushes `*MPUData` on them.
  `CloseMPU()` stops it, idempotently (`closeOnce`). Never make channels inside the goroutine:
  that was the race fixed in #8. `TestChannelsReadyOnStart` guards it. Run `make race`.
- **Never panic** on an I2C error. Return it, or set the error fields in `MPUData`. stratux has
  crashed on this before.
- IMU output is `MPUData` (G1..3 °/s, A1..3 G, M1..3 µT, Temp, timestamps/DT), so that the `ahrs`
  layer and roastbeef take a new IMU in place of the old one.

## Register hazards

- `SetGyroLPF` / `SetAccelLPF` take a **cutoff in Hz**, not the sample-rate divider.
- ICM20948 Bank 2 `GYRO_CONFIG_1` (0x01) and `ACCEL_CONFIG` (0x14) hold DLPFCFG `[5:3]`, FS_SEL
  `[2:1]` and FCHOICE `[0]` in one register. Always read-modify-write with `BITS_ICM_DLPF_MASK` /
  `BITS_ICM_FS_SEL_MASK`. `BITS_FS_MASK` / `BITS_DLPF_CFG_MASK` in `icm20948/dmp_constants.go`
  are stale MPU9250 values, and wrong for this chip.
- An unsupported sensitivity must return early. Writing range bits 0 left the scale at 0, and
  every reading came out as zero.
- MPU-family temperature formulas differ by WHO_AM_I (`tempConversion`).
- These are silent wrong-data bugs: nothing logs them. Test for them.

## Calibration files

`/etc/icm20948cal.json` (`mpuCalData` load/save) holds the accel/gyro bias; its magnetometer
values are ignored, and `/etc/mpu9250cal.json` is no longer read (#13). Add fields only, never
rename or remove one, and keep the JSON tags.
`load()` failing falls back to `reset()`, so tests run without `/etc` files.

## Testing without hardware

Every driver test package has a `fakeBus` that embeds `embd.I2CBus` and implements
`ReadByteFromReg`, `ReadWordFromReg` and `WriteByteToReg` (registers from a map, writes
dropped). Recipes:

- **Whole constructor:** `var b embd.I2CBus = bus; mpu, err := NewXXXAt(&b, …, enableMag=false,
  applyHWOffsets=false)`, then `mpu.CloseMPU()`. It runs the full init sequence in about 0.7 s.
- **Address:** wrap `fakeBus` in a recorder that also implements `WriteToReg` (used by
  `memWrite`), and assert that every transaction hit the address. See
  `mpu9250/address_test.go`.
- **Read loop:** see `TestReadings` and `TestCloseMPU` in either driver; faults are in
  `buserror_test.go`, `TestOverflow` and `TestStoppedMagIsNotCurrent`.
- **Bosch compensation math:** feed the datasheet's worked example (`TestBMP280Math`).
- A test that opens a real bus must skip off-Pi: `embd.NewI2CBus` panics on an unsupported host
  (see `openI2CBus` in `bmp280/test/bmp280_test.go`).
- Make the test fail first: revert the fix, see it fail, restore it.

Then follow the skill `goflying-finish-change`. In the report, say that bus timing and the real
chip are unverified until a bench check.

package icm20948

import (
	"bytes"
	"errors"
	"log"
	"os"
	"strings"
	"sync"
	"testing"
	"time"

	"github.com/kidoman/embd"
)

var errTestBus = errors.New("test bus error")

// failBus is an I2C bus on which every register reads 0x0100, except that reads
// of the registers in bad fail, or of all of them, and the writes too, while
// dead is set.  0x0100 has a low byte of 0, so the magnetometer is not flagged
// as overrun.
type failBus struct {
	embd.I2CBus
	mu   sync.Mutex
	dead bool
	bad  map[byte]bool
}

func (b *failBus) set(dead bool, bad ...byte) {
	b.mu.Lock()
	defer b.mu.Unlock()
	b.dead, b.bad = dead, map[byte]bool{}
	for _, r := range bad {
		b.bad[r] = true
	}
}

func (b *failBus) ReadWordFromReg(addr, reg byte) (uint16, error) {
	b.mu.Lock()
	defer b.mu.Unlock()
	if b.dead || b.bad[reg] {
		return 0, errTestBus
	}
	return 0x0100, nil
}

// ReadFromReg reads a block, which fails if any register in it is bad.  The
// magnetometer's ready flag is set, and its overflow flag is not.
func (b *failBus) ReadFromReg(addr, reg byte, v []byte) error {
	b.mu.Lock()
	defer b.mu.Unlock()
	for i := range v {
		if b.dead || b.bad[reg+byte(i)] {
			return errTestBus
		}
		v[i] = byte(1 - i%2) // 0x0100, high byte first
	}
	return nil
}

func (b *failBus) WriteByteToReg(addr, reg, value byte) error {
	b.mu.Lock()
	defer b.mu.Unlock()
	if b.dead {
		return errTestBus
	}
	return nil
}

func startFailBus(t *testing.T) (*failBus, *ICM20948) {
	bus := &failBus{}
	mpu := &ICM20948{i2cbus: bus, sampleRate: 50, enableMag: true, scaleGyro: 1, scaleAccel: 1}
	mpu.mpuCalData.reset()
	mpu.start()
	t.Cleanup(mpu.CloseMPU)
	return bus, mpu
}

// window returns an average made only of samples read after the call.
func window(mpu *ICM20948) *MPUData {
	time.Sleep(30 * time.Millisecond) // a sample already being read
	<-mpu.CAvg
	time.Sleep(120 * time.Millisecond)
	return <-mpu.CAvg
}

func checkGood(t *testing.T, when string, d *MPUData) {
	t.Helper()
	if d.GAError != nil || d.MagError != nil || d.N == 0 || d.NM == 0 {
		t.Fatalf("%s: N=%d NM=%d GAError=%v MagError=%v, want samples and no error", when, d.N, d.NM, d.GAError, d.MagError)
	}
	for _, v := range []float64{d.G1, d.G2, d.G3, d.A1, d.A2, d.A3} {
		if v != 256 {
			t.Fatalf("%s: averaged %+v, want 256 on every axis", when, *d)
		}
	}
}

// A dead bus is an error in both outputs, with no sample counted, and the
// values come back with the bus.  The failed reads used to be averaged in as
// zeros with no error, so roastbeef never learned that its IMU had stopped (#12).
func TestDeadBus(t *testing.T) {
	var logged bytes.Buffer
	log.SetOutput(&logged)
	defer log.SetOutput(os.Stderr)

	bus, mpu := startFailBus(t)
	checkGood(t, "before", window(mpu))

	bus.set(true)
	d := window(mpu)
	if d.N != 0 || d.GAError == nil || !strings.Contains(d.GAError.Error(), errTestBus.Error()) {
		t.Errorf("dead bus: N=%d GAError=%v, want 0 and the bus error", d.N, d.GAError)
	}
	if d.NM != 0 || d.MagError == nil || !strings.Contains(d.MagError.Error(), errTestBus.Error()) {
		t.Errorf("dead bus: NM=%d MagError=%v, want 0 and the bus error", d.NM, d.MagError)
	}
	c1 := <-mpu.C
	time.Sleep(60 * time.Millisecond)
	c2 := <-mpu.C
	if c2.N != 0 || c2.NM != 0 || c2.GAError == nil || c2.MagError == nil {
		t.Errorf("dead bus: C gives N=%d NM=%d GAError=%v MagError=%v", c2.N, c2.NM, c2.GAError, c2.MagError)
	}
	if !c2.T.Equal(c1.T) || !c2.TM.Equal(c1.TM) {
		t.Error("dead bus: T or TM advances without a good sample")
	}

	bus.set(false)
	checkGood(t, "after", window(mpu))

	mpu.CloseMPU() // the loop has done its last logging
	if n := strings.Count(logged.String(), "Warning: error reading"); n != 2 {
		t.Errorf("%d warnings for one failure of the bus, want 1 for gyro/accel and 1 for the magnetometer", n)
	}
}

// One bad register fails the sample, whichever it is.  Each read used to
// overwrite the error of the one before, in the random order of a map.
func TestOneBadRegister(t *testing.T) {
	bus, mpu := startFailBus(t)
	for _, reg := range []byte{ICMREG_GYRO_XOUT_H, ICMREG_ACCEL_ZOUT_H, ICMREG_TEMP_OUT_H} {
		bus.set(false, reg)
		if d := window(mpu); d.N != 0 || d.GAError == nil || d.MagError != nil {
			t.Errorf("register 0x%02X bad: N=%d GAError=%v MagError=%v, want only a gyro/accel error", reg, d.N, d.GAError, d.MagError)
		}
	}
	bus.set(false, AK09916HXL)
	if d := window(mpu); d.NM != 0 || d.MagError == nil || d.GAError != nil {
		t.Errorf("magnetometer register bad: NM=%d MagError=%v GAError=%v, want only a magnetometer error", d.NM, d.MagError, d.GAError)
	}
}

// An average over a failure is the mean of the good samples only.
func TestFailedSamplesNotAveraged(t *testing.T) {
	bus, mpu := startFailBus(t)
	window(mpu)
	time.Sleep(100 * time.Millisecond)
	bus.set(true)
	time.Sleep(100 * time.Millisecond)
	bus.set(false)
	time.Sleep(100 * time.Millisecond)
	checkGood(t, "window with a failure in it", <-mpu.CAvg)
}

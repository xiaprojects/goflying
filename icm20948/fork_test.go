package icm20948

import (
	"sync/atomic"
	"testing"
	"time"

	"github.com/kidoman/embd"
)

// fakeBus is an I2C bus on which every register reads as regs[reg], or 0, and
// writes are dropped; reads counts the reads.  The rest of embd.I2CBus is left
// nil: the read loop does not use it.
type fakeBus struct {
	embd.I2CBus
	regs  map[byte]uint16
	reads int64
}

func (b *fakeBus) ReadByteFromReg(addr, reg byte) (byte, error) {
	atomic.AddInt64(&b.reads, 1)
	return byte(b.regs[reg]), nil
}
func (b *fakeBus) ReadWordFromReg(addr, reg byte) (uint16, error) {
	atomic.AddInt64(&b.reads, 1)
	return b.regs[reg], nil
}
func (b *fakeBus) ReadFromReg(addr, reg byte, v []byte) error {
	atomic.AddInt64(&b.reads, 1)
	return nil
}
func (b *fakeBus) WriteByteToReg(addr, reg, value byte) error { return nil }

// CloseMPU stops the read goroutine: no bus traffic once it has returned, the
// channels close, and a second call returns.  The loop used to break out of its
// select only, so it went on polling the bus and serving CAvg after the close.
func TestCloseMPU(t *testing.T) {
	bus := &fakeBus{}
	mpu := &ICM20948{i2cbus: bus, sampleRate: 50, enableMag: true}
	mpu.mpuCalData.reset()
	mpu.start()
	time.Sleep(200 * time.Millisecond) // let the read loop accumulate, as NewICM20948 waits
	<-mpu.CAvg

	mpu.CloseMPU()
	reads := atomic.LoadInt64(&bus.reads)
	select {
	case d, ok := <-mpu.CAvg:
		if ok {
			t.Fatalf("CAvg still delivers after CloseMPU: %d gyro samples", d.N)
		}
	case <-time.After(time.Second):
		t.Fatal("CAvg neither delivers nor closes after CloseMPU")
	}
	time.Sleep(100 * time.Millisecond) // five sample periods
	if n := atomic.LoadInt64(&bus.reads) - reads; n != 0 {
		t.Errorf("%d bus reads after CloseMPU returned", n)
	}

	done := make(chan struct{})
	go func() { mpu.CloseMPU(); close(done) }()
	select {
	case <-done:
	case <-time.After(time.Second):
		t.Fatal("a second CloseMPU blocks")
	}
}

// The channels exist once start returns, with no wait: the caller and
// CloseMPU use them straight away.  readSensors used to make them itself, so
// a caller that did not sleep long enough read nil channels, and blocked on
// them forever (#8; go test -race reported the unsynchronised write).
func TestChannelsReadyOnStart(t *testing.T) {
	mpu := &ICM20948{i2cbus: &fakeBus{}, sampleRate: 50}
	mpu.mpuCalData.reset()
	mpu.start()
	if mpu.C == nil || mpu.CAvg == nil || mpu.CBuf == nil || mpu.cClose == nil {
		t.Fatal("a channel is nil after start")
	}
	select {
	case <-mpu.C:
	case <-time.After(time.Second):
		t.Fatal("C delivers nothing within 1 s of start")
	}
	mpu.CloseMPU()
}

package bmp280

import (
	"errors"
	"sync"
	"sync/atomic"
	"testing"
	"time"

	"github.com/kidoman/embd"
)

// fakeBus answers every register read with zeroes, or fails every read while
// failing is set. It counts the reads.
type fakeBus struct {
	embd.I2CBus
	mu      sync.Mutex
	failing bool
	reads   int64
}

func (b *fakeBus) setFailing(f bool) {
	b.mu.Lock()
	b.failing = f
	b.mu.Unlock()
}

func (b *fakeBus) ReadFromReg(addr, reg byte, value []byte) error {
	atomic.AddInt64(&b.reads, 1)
	b.mu.Lock()
	defer b.mu.Unlock()
	if b.failing {
		return errors.New("remote I/O error")
	}
	for i := range value {
		value[i] = 0
	}
	return nil
}

func (b *fakeBus) WriteByteToReg(addr, reg, value byte) error { return nil }

func newTestBMP(bus *fakeBus) *BMP280 {
	var i2c embd.I2CBus = bus
	bmp := &BMP280{
		i2cbus: &i2c,
		Delay:  10 * time.Millisecond,
		t:      time.Now(),
		DigT:   map[int]int32{1: 27504, 2: 26435, 3: -1000},
		DigP:   map[int]int64{1: 36477, 2: -10685, 3: 3024, 4: 2855, 5: 140, 6: -7, 7: 15500, 8: -14600, 9: 6000},
	}
	bmp.start()
	return bmp
}

// T is the time of the last successful read: it advances while the chip
// answers and stops while every read fails, then moves again when the chip
// comes back. It used to be the time of the last tick, failed or not, so a
// dead chip's last values looked fresh for ever (roastbeef flight 2026-12-06:
// a frozen 2798 ft served as live for 58 min).
func TestTStopsWhileReadsFail(t *testing.T) {
	bus := &fakeBus{}
	bmp := newTestBMP(bus)
	defer bmp.Close()

	time.Sleep(50 * time.Millisecond)
	live := (<-bmp.C).T
	if live <= 0 {
		t.Fatalf("T = %v after reads that worked, want > 0", live)
	}

	bus.setFailing(true)
	time.Sleep(30 * time.Millisecond) // let a read in flight finish
	frozen := (<-bmp.C).T
	time.Sleep(100 * time.Millisecond) // ten periods, all failing
	if got := (<-bmp.C).T; got != frozen {
		t.Errorf("T moved from %v to %v while every read failed", frozen, got)
	}

	bus.setFailing(false)
	time.Sleep(50 * time.Millisecond)
	if got := (<-bmp.C).T; got <= frozen {
		t.Errorf("T = %v after the chip came back, want > %v", got, frozen)
	}
}

// Before the first successful read T is negative, never a fresh-looking time.
func TestTNegativeBeforeFirstRead(t *testing.T) {
	bus := &fakeBus{failing: true}
	bmp := newTestBMP(bus)
	defer bmp.Close()

	time.Sleep(50 * time.Millisecond)
	if got := (<-bmp.C).T; got >= 0 {
		t.Errorf("T = %v with no successful read, want < 0", got)
	}
}

// Close stops the read goroutine: C closes, the bus is left alone, and a second
// Close returns. The loop used to break out of its select only, so it went on
// polling the bus after Close, and a second Close blocked for ever.
func TestClose(t *testing.T) {
	bus := &fakeBus{}
	bmp := newTestBMP(bus)
	time.Sleep(30 * time.Millisecond)
	<-bmp.C

	bmp.Close()
	select {
	case d, ok := <-bmp.C:
		if ok {
			t.Fatalf("C still delivers after Close: %+v", *d)
		}
	case <-time.After(time.Second):
		t.Fatal("C neither delivers nor closes after Close")
	}
	reads := atomic.LoadInt64(&bus.reads)
	time.Sleep(50 * time.Millisecond) // five periods
	if n := atomic.LoadInt64(&bus.reads) - reads; n != 0 {
		t.Errorf("%d bus reads after Close returned", n)
	}

	done := make(chan struct{})
	go func() { bmp.Close(); close(done) }()
	select {
	case <-done:
	case <-time.After(time.Second):
		t.Fatal("a second Close blocks")
	}
}

// The channels exist as soon as start returns: the caller reads C at once.
func TestChannelsReadyOnStart(t *testing.T) {
	bmp := newTestBMP(&fakeBus{})
	defer bmp.Close()
	if bmp.C == nil || bmp.CBuf == nil || bmp.cClose == nil {
		t.Fatal("a channel is nil after start")
	}
	select {
	case <-bmp.C:
	case <-time.After(time.Second):
		t.Fatal("C does not deliver")
	}
}

// The read error names the bus error; it printed the nil result instead
// ("%!s(<nil>)", 71 640 lines on 2026-12-06).
func TestReadErrorNamesBusError(t *testing.T) {
	var i2c embd.I2CBus = &fakeBus{failing: true}
	bmp := &BMP280{i2cbus: &i2c}
	err := bmp.i2cReadBytes(RegisterPressDataMSB, make([]byte, 6))
	if err == nil || err.Error() != "BMP280 Error reading from F7: remote I/O error" {
		t.Errorf("error = %v", err)
	}
}

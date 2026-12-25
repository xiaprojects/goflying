package icm20948

import (
	"sync"
	"testing"

	"github.com/kidoman/embd"
)

// addrBus is a fakeBus that also records the I2C address of every transaction.
type addrBus struct {
	fakeBus
	mu   sync.Mutex
	seen map[byte]int
}

func (b *addrBus) record(addr byte) {
	b.mu.Lock()
	defer b.mu.Unlock()
	if b.seen == nil {
		b.seen = map[byte]int{}
	}
	b.seen[addr]++
}

func (b *addrBus) ReadByteFromReg(addr, reg byte) (byte, error) {
	b.record(addr)
	return b.fakeBus.ReadByteFromReg(addr, reg)
}
func (b *addrBus) ReadWordFromReg(addr, reg byte) (uint16, error) {
	b.record(addr)
	return b.fakeBus.ReadWordFromReg(addr, reg)
}
func (b *addrBus) ReadFromReg(addr, reg byte, v []byte) error {
	b.record(addr)
	return b.fakeBus.ReadFromReg(addr, reg, v)
}
func (b *addrBus) WriteByteToReg(addr, reg, value byte) error {
	b.record(addr)
	return nil
}
func (b *addrBus) WriteToReg(addr, reg byte, value []byte) error {
	b.record(addr)
	return nil
}

// A chip strapped AD0 high answers at 0x69 only, so the driver must address
// every transaction of the init sequence and the read loop there, and the
// default constructor must keep using 0x68.
func TestICM20948Address(t *testing.T) {
	for _, tc := range []struct {
		name string
		addr byte
		open func(*embd.I2CBus) (*ICM20948, error)
	}{
		{"NewICM20948 (AD0 low)", 0x68, func(b *embd.I2CBus) (*ICM20948, error) {
			return NewICM20948(b, 250, 4, 50, false, false)
		}},
		{"NewICM20948At 0x68", 0x68, func(b *embd.I2CBus) (*ICM20948, error) {
			return NewICM20948At(b, 0x68, 250, 4, 50, false, false)
		}},
		{"NewICM20948At 0x69 (AD0 high)", 0x69, func(b *embd.I2CBus) (*ICM20948, error) {
			return NewICM20948At(b, 0x69, 250, 4, 50, false, false)
		}},
	} {
		bus := &addrBus{}
		var i2c embd.I2CBus = bus
		mpu, err := tc.open(&i2c)
		if err != nil {
			t.Fatalf("%s: %v", tc.name, err)
		}
		mpu.CloseMPU()

		bus.mu.Lock()
		if bus.seen[tc.addr] == 0 {
			t.Errorf("%s: no transaction at 0x%02X", tc.name, tc.addr)
		}
		for a, n := range bus.seen {
			if a != tc.addr {
				t.Errorf("%s: %d transactions at 0x%02X, want all at 0x%02X", tc.name, n, a, tc.addr)
			}
		}
		bus.mu.Unlock()
	}
}

// A ICM20948 built as a struct literal, as the package's own tests do, has no
// address set and talks to MPU_ADDRESS.
func TestICM20948DefaultAddress(t *testing.T) {
	if got := (&ICM20948{}).addr(); got != MPU_ADDRESS {
		t.Errorf("zero-value address 0x%02X, want MPU_ADDRESS 0x%02X", got, MPU_ADDRESS)
	}
}

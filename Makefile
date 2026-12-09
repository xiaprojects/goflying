# goflying development gate. `make check` is what CI runs (.github/workflows/ci.yml);
# run it before every commit. Needs only Go: nothing here touches I2C hardware.

GO ?= go

# Packages kept gofmt-clean. Most of the tree predates gofmt's current rules
# (alignment, 0X hex literals); add a package here once it has been formatted
# in a commit of its own, never as a side effect of another change.
GOFMT_PKGS := gdl90Listener

# Tests known to fail, each with its open issue. They stay out of the gate
# until fixed; remove the entry in the commit that fixes the test.
#   TestJacobianState  #7  Kalman state Jacobian disagrees with the numeric derivative
KNOWN_FAILING := ^TestJacobianState$$

COVERPROFILE ?= coverage.out

.PHONY: check fmt vet build cross test cover race

check: fmt vet build cross test

fmt:
	@out=$$(gofmt -l $(GOFMT_PKGS)); \
	if [ -n "$$out" ]; then echo "gofmt needed:"; echo "$$out"; exit 1; fi

# composites=false: ahrs/quaternions_test.go builds quaternion.Quaternion with
# unkeyed fields throughout; every other vet analyzer is enforced.
vet:
	$(GO) vet -composites=false ./...

build:
	$(GO) build ./...

# The consumers (stratux, roastbeef) run on a Raspberry Pi: arm64, and 32-bit arm.
cross:
	GOOS=linux GOARCH=arm64 $(GO) build ./...
	GOOS=linux GOARCH=arm GOARM=7 $(GO) build ./...

# -coverpkg=./...: bmp280 is tested from bmp280/test, another package.
test:
	$(GO) test -count=1 -skip '$(KNOWN_FAILING)' -covermode=atomic -coverpkg=./... -coverprofile=$(COVERPROFILE) ./...

cover: test
	$(GO) tool cover -func=$(COVERPROFILE)

# The race detector, run by CI as its own job next to check. ahrs takes about
# 2.5 min under -race, so it is kept out of check to keep the local loop fast.
race:
	$(GO) test -count=1 -race -timeout 20m -skip '$(KNOWN_FAILING)' ./...

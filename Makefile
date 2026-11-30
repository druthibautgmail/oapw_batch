# OAPW Batch-Prozessor
# Pakete (Raspberry Pi OS / Debian):  sudo apt install build-essential pkg-config libsndfile1-dev libflac-dev libfftw3-dev
# macOS (Homebrew):                    brew install pkg-config libsndfile flac fftw

CXX      ?= g++
CXXFLAGS ?= -O3 -std=c++17 -Wall -Wextra
# RPi4: make ARCH=-mcpu=cortex-a72   RPi5: make ARCH=-mcpu=cortex-a76
ARCH     ?=
PKGS      = sndfile flac fftw3

SRC = oapw_batch.cpp BatchRaceProcessor.cpp FlacIO.cpp RACEDspEngine.cpp FirEq.cpp

oapw_batch: $(SRC) BatchRaceProcessor.h FlacIO.h RACEDspEngine.h FirEq.h
	$(CXX) $(CXXFLAGS) $(ARCH) $(shell pkg-config --cflags $(PKGS)) -o $@ $(SRC) $(shell pkg-config --libs $(PKGS)) -lpthread

clean:
	rm -f oapw_batch

.PHONY: clean

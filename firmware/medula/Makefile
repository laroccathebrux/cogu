# The medula firmware on the computer: the generated headers, the native tests, and the shared library the
# simulator loads (sim/brain/medula_c.py). The ESP32 build is esp32/ (PlatformIO).
#     make -C firmware/medula            # headers + library + tests
#     make -C firmware/medula test
#     make -C firmware/medula screens    # every OLED screen as text (U8g2 from esp32/'s PlatformIO libraries)

# relative paths: make cannot handle the spaces in the repo path
ROOT := ../..
OUT := $(ROOT)/build/medula
CXX ?= c++
CXXFLAGS ?= -O2 -std=c++17 -Wall -Wextra -Werror -fno-fast-math
INC := -Isrc -Igen
CORE := src/mlp.cpp src/protocol.cpp src/controllers.cpp src/medula.cpp src/imu.cpp
HEADERS := $(wildcard src/*.h) gen/cogu_policies.h gen/cogu_params.h
UNAME := $(shell uname)
LIB := $(OUT)/libcogu_medula.$(if $(filter Darwin,$(UNAME)),dylib,so)

all: $(LIB) test

gen/cogu_policies.h: tools/export.py
	cd $(ROOT) && uv run python firmware/medula/tools/export.py

gen/cogu_params.h: gen/cogu_policies.h

$(LIB): $(CORE) src/sil.cpp $(HEADERS)
	@mkdir -p $(OUT)
	$(CXX) $(CXXFLAGS) $(INC) -shared -fPIC -o $@ $(CORE) src/sil.cpp

$(OUT)/test_native: $(CORE) test/test_native.cpp $(HEADERS)
	@mkdir -p $(OUT)
	$(CXX) $(CXXFLAGS) $(INC) -o $@ $(CORE) test/test_native.cpp

test: $(OUT)/test_native
	$(OUT)/test_native

lib: $(LIB)

U8G2 := esp32/.pio/libdeps/waveshare_servo_driver/U8g2/src

$(OUT)/screens: esp32/tools/screens.cpp esp32/src/screen.cpp esp32/src/screen.h
	@test -d $(U8G2) || (cd esp32 && pio pkg install)
	@mkdir -p $(OUT)/u8g2
	cd $(OUT)/u8g2 && $(CC) -O1 -w -c ../../../firmware/medula/$(U8G2)/clib/*.c
	$(CXX) -O1 -std=c++17 -Wall -Isrc -Iesp32/src -I$(U8G2) -o $@ esp32/tools/screens.cpp esp32/src/screen.cpp \
		$(OUT)/u8g2/*.o

screens: $(OUT)/screens
	$(OUT)/screens

.PHONY: all test lib screens

CXX ?= c++
BUILD ?= build
KDIR ?= /lib/modules/$(shell uname -r)/build
USER_FLAGS = -std=c++17 -Wall -Wextra -Wno-misleading-indentation -Iinclude -Iuserspace
HEADERS = $(wildcard include/*.h userspace/*.hpp)

.PHONY: all check module
all: $(BUILD)/link-info

$(BUILD):
	mkdir -p "$@"

$(BUILD)/link-info: examples/link-info.cpp $(HEADERS) | $(BUILD)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(USER_FLAGS) "$<" $(LDFLAGS) -o "$@"

$(BUILD)/channel-test: tests/channel_test.cpp $(HEADERS) | $(BUILD)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(USER_FLAGS) -O2 "$<" $(LDFLAGS) -o "$@"

check: $(BUILD)/link-info $(BUILD)/channel-test
	"$(BUILD)/channel-test"

module:
	$(MAKE) -C "$(KDIR)" M="$(CURDIR)/driver" modules

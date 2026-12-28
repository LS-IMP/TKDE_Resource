CXX ?= g++
CXXFLAGS ?= -O3
BUILD_DIR ?= build
SOURCES := $(sort $(wildcard *.cpp))
OBJECTS := $(patsubst %.cpp,$(BUILD_DIR)/%.o,$(SOURCES))

.PHONY: all clean
all: $(BUILD_DIR)/LS-IMP

$(BUILD_DIR)/LS-IMP: $(OBJECTS)
	$(CXX) $(LDFLAGS) -static -pthread -Wl,-u,pthread_cond_destroy $^ -lm -o $@

$(BUILD_DIR)/%.o: %.cpp | $(BUILD_DIR)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -std=c++17 -pthread -MMD -MP -c $< -o $@

$(BUILD_DIR):
	mkdir -p $@

-include $(OBJECTS:.o=.d)

clean:
	$(RM) $(OBJECTS) $(OBJECTS:.o=.d) $(BUILD_DIR)/LS-IMP

# Test "host" dei firmware: compilano i .ino veri sul PC contro i mock in
# mocks/ e ne verificano la logica (isteresi, tempi minimi, MQTT, flash...).
#
#   make test                       # compila ed esegue tutto
#   make test ARDUINOJSON_DIR=...   # se ArduinoJson non è nella cartella standard
#
# ArduinoJson è l'unica libreria vera usata (header-only). Di default si usa
# quella installata da Arduino IDE / arduino-cli; se manca, viene scaricata.

ARDUINOJSON_VERSION ?= v7.4.3
ARDUINO_LIBS ?= $(HOME)/Documents/Arduino/libraries
ifneq ($(wildcard $(ARDUINO_LIBS)/ArduinoJson/src/ArduinoJson.h),)
  ARDUINOJSON_DIR ?= $(ARDUINO_LIBS)/ArduinoJson/src
else
  ifneq ($(wildcard $(HOME)/Arduino/libraries/ArduinoJson/src/ArduinoJson.h),)
    ARDUINOJSON_DIR ?= $(HOME)/Arduino/libraries/ArduinoJson/src
  else
    ARDUINOJSON_DIR ?= build/ArduinoJson/src
  endif
endif

# Adafruit GFX vera (stessa versione della CI): il display dei test disegna
# pixel veri con gli stessi caratteri dell'OLED.
GFX_VERSION ?= 2.0.1
ifneq ($(wildcard $(ARDUINO_LIBS)/Adafruit_GFX_Library/src/Adafruit_GFX.cpp),)
  GFX_DIR ?= $(ARDUINO_LIBS)/Adafruit_GFX_Library/src
else
  ifneq ($(wildcard $(HOME)/Arduino/libraries/Adafruit_GFX_Library/src/Adafruit_GFX.cpp),)
    GFX_DIR ?= $(HOME)/Arduino/libraries/Adafruit_GFX_Library/src
  else
    GFX_DIR ?= build/Adafruit-GFX/src
  endif
endif

CXX ?= c++
CXXFLAGS ?= -std=c++17 -g -O0 -Wall -Wno-unused-function -Wno-unused-variable \
            -Wno-format-truncation -Wno-unknown-warning-option -fsanitize=address,undefined
INCLUDES = -DARDUINO=10819 -Imocks -I$(ARDUINOJSON_DIR) -I$(GFX_DIR)

SKETCH_C = ../../centralina_termostati_4rele/centralina_termostati_4rele.ino
SKETCH_K = ../../centralina_serrande_clima/centralina_serrande_clima.ino
SKETCH_T = ../../sketch_termiostati_mqtt_per_homeassistant_V1/sketch_termiostati_mqtt_per_homeassistant_V1.ino

.PHONY: test clean
test: check-shared build/test_centralina build/test_clima build/test_termostato
	./build/test_centralina
	./build/test_clima
	./build/test_termostato

build/Adafruit-GFX/src/Adafruit_GFX.cpp:
	git clone --quiet --depth 1 --branch $(GFX_VERSION) https://github.com/adafruit/Adafruit-GFX-Library.git build/Adafruit-GFX

# La libreria GFX si compila a parte, senza -Wall (gli avvisi sono suoi, non nostri).
build/Adafruit_GFX.o: $(GFX_DIR)/Adafruit_GFX.cpp $(wildcard mocks/*.h)
	@mkdir -p build
	$(CXX) $(filter-out -Wall,$(CXXFLAGS)) -w $(INCLUDES) -c $< -o $@

build/ArduinoJson/src/ArduinoJson.h:
	git clone --quiet --depth 1 --branch $(ARDUINOJSON_VERSION) https://github.com/bblanchon/ArduinoJson.git build/ArduinoJson

build/test_centralina: test_centralina.cpp harness.h $(wildcard mocks/*.h) $(SKETCH_C) ../../centralina_termostati_4rele/PiZaffLog.h build/Adafruit_GFX.o | $(ARDUINOJSON_DIR)/ArduinoJson.h
	@mkdir -p build
	$(CXX) $(CXXFLAGS) $(INCLUDES) -x c++ $< -x none build/Adafruit_GFX.o -o $@

build/test_clima: test_clima.cpp harness.h $(wildcard mocks/*.h) $(SKETCH_K) ../../centralina_serrande_clima/PiZaffLog.h build/Adafruit_GFX.o | $(ARDUINOJSON_DIR)/ArduinoJson.h
	@mkdir -p build
	$(CXX) $(CXXFLAGS) $(INCLUDES) -x c++ $< -x none build/Adafruit_GFX.o -o $@

build/test_termostato: test_termostato.cpp harness.h $(wildcard mocks/*.h) $(SKETCH_T) ../../sketch_termiostati_mqtt_per_homeassistant_V1/PiZaffLog.h build/Adafruit_GFX.o | $(ARDUINOJSON_DIR)/ArduinoJson.h
	@mkdir -p build
	$(CXX) $(CXXFLAGS) $(INCLUDES) -x c++ $< -x none build/Adafruit_GFX.o -o $@

clean:
	rm -rf build

# PiZaffLog.h esiste in tutte le cartelle degli sketch: devono restare uguali
.PHONY: check-shared
check-shared:
	@cmp -s ../../centralina_termostati_4rele/PiZaffLog.h ../../sketch_termiostati_mqtt_per_homeassistant_V1/PiZaffLog.h \
	  || { echo "ERRORE: le copie di PiZaffLog.h sono diverse"; exit 1; }
	@cmp -s ../../centralina_termostati_4rele/PiZaffLog.h ../../centralina_serrande_clima/PiZaffLog.h \
	  || { echo "ERRORE: le copie di PiZaffLog.h sono diverse"; exit 1; }

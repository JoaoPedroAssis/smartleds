#include <Arduino.h>
#include "BluetoothA2DPSink.h"
#include <FastLED.h>
#include <freertos/FreeRTOS.h>
#include <freertos/stream_buffer.h>
#include <freertos/ringbuf.h>

#include <SoundAnalyzer.h>


// LED settings
#define NUM_LEDS 60
#define LED_PIN 32
#define INIT_BRIGHTNESS 100
#define BASS_LEDS 15

// StreamBuffer
#define BUFFER_SIZE 4
#define BUFFER_SLOT 128
#define BUFFER_TRIGGER 1

// Bands
enum Bands {
  SUB_BASS,
  BASS,
  LOWER_MID,
  MID,
  HIGH_MID,
  PRESENCE,
  BRILLIANCE,
};


/* --------- VARIABLES ----------- */

// LED STUFF
CRGB leds[NUM_LEDS];
CRGB dots[NUM_LEDS];

CRGBPalette16 purplePalette = CRGBPalette16 (
    CRGB::DarkViolet,
    CRGB::DarkViolet,
    CRGB::DarkViolet,
    CRGB::DarkViolet,
    
    CRGB::Magenta,
    CRGB::Magenta,
    CRGB::Linen,
    CRGB::Linen,
    
    CRGB::Magenta,
    CRGB::Magenta,
    CRGB::DarkViolet,
    CRGB::DarkViolet,

    CRGB::DarkViolet,
    CRGB::DarkViolet,
    CRGB::Linen,
    CRGB::Linen
);

DEFINE_GRADIENT_PALETTE( green ) {
    0,   1, 22,  1,
  130,   1,168,  2,
  255,   1, 22,  1};


DEFINE_GRADIENT_PALETTE( purple ) {
    0,   2,  1,  8,
   94,  79,  2,212,
  140, 110, 11,197,
  255,   2,  1,  8};


DEFINE_GRADIENT_PALETTE ( sunset ) {
  0  , 120 , 0  , 0,
  22 , 179 , 22 , 0,
  51 , 255 , 104, 0,
  85 , 167 , 22 , 18,
  135, 100 , 0  , 103,
  198 , 16  , 0  , 130,
  255 , 0 , 0, 160};

CRGBPalette16 SunsetPallete = sunset;
CRGBPalette16 PurplePallete = purple;
CRGBPalette16 GreenPallete  = green;




// BLUETOOTH STUFF
BluetoothA2DPSink a2dp_sink;
int cont = 0;

// BUFFERs
RingbufHandle_t sample_buffer;
float *blt_output_buffer, *fft_input_buffer;

// FFT
SoundAnalyzer *sound_analyzer = new SoundAnalyzer();

void read_data_stream(const uint8_t *data, uint32_t length) {
  cont++;

  int16_t *values = (int16_t*) data;

  int buff_idx = 0;
  size_t buffer_bytes_to_send = SAMPLES * sizeof(float);
  size_t bytes_sent;
  for (int i = 0; i < SAMPLES * 2; i+=2) {
    blt_output_buffer[buff_idx] = (values[i] + values[i+1]) /2.0f;
    buff_idx++;
  }

  UBaseType_t res =  xRingbufferSend(sample_buffer, blt_output_buffer, buffer_bytes_to_send, pdMS_TO_TICKS(1000));
  if (res != pdTRUE) {
    // Serial.printf("                                       NAO ENVIOU!\n");
  } else {
    // Serial.printf("ENVIOU!\n");
  }
}

void calculateFFT(void *parameters) {
  size_t bytes_received;
  size_t buffer_bytes_to_receive = SAMPLES * BUFFER_TRIGGER * sizeof(float);

  while (1) {
    size_t item_byte_size;   
    fft_input_buffer = (float *) xRingbufferReceive(sample_buffer, &item_byte_size, portMAX_DELAY);

    size_t item_size = item_byte_size / sizeof(float);

    //Check received item
    if (fft_input_buffer != NULL) {
      vRingbufferReturnItem(sample_buffer, (void *) fft_input_buffer);
      // Serial.printf("RECEBEU! | SIZE: %d\n", item_size);
    } else {
        // //Failed to receive item
        // Serial.printf("NAO RECEBEU!\n");
        continue;
    }

    sound_analyzer->set_data(fft_input_buffer, item_byte_size);
    double * bands = sound_analyzer->get_bands();


    double bass = bands[BASS];

    double presence = bands[PRESENCE];
    double brilliance = bands[BRILLIANCE];




    int draw_bass = (int) sound_analyzer->mapd(bass, 0.0, 1.0, 0.0, 14.0);

    if (draw_bass > 14) {
      continue;
    }

    // Background: smooth noise tied to treble energy (less random, more reactive)
    static float mid_smooth = 0.0f;
    static float treble_smooth = 0.0f;
    static uint16_t noise_time = 0;
    static uint16_t sparkle_pos = NUM_LEDS / 2;
    static int8_t sparkle_dir = 1;

    double mid_raw = (bands[LOWER_MID] + bands[MID] + bands[HIGH_MID]) / 3.0;
    double treble_raw = (presence + brilliance) / 2.0;

    mid_smooth = 0.85f * mid_smooth + 0.15f * (float)mid_raw;
    treble_smooth = 0.85f * treble_smooth + 0.15f * (float)treble_raw;

    uint8_t noise_speed = (uint8_t) sound_analyzer->mapd(treble_smooth, 0.0, 1.0, 1.0, 8.0);
    noise_time += noise_speed;

    const uint8_t noise_scale = 25;
    for (int i = 0; i < NUM_LEDS; i++) {
      uint8_t n = inoise8(i * noise_scale, noise_time);
      leds[i] = ColorFromPalette(PurplePallete, n, 80);
    }

    // Bass: mirrored red bars on the ends
    for (int i = 0; i < draw_bass; i++) {
      leds[i] = CRGB::Red;
      leds[NUM_LEDS - 1 - i] = CRGB::Red;
    }

    // Mids: center-expanding bars, smoothed
    int half = NUM_LEDS / 2;
    int max_mid = half - BASS_LEDS;
    int draw_mid = constrain((int) sound_analyzer->mapd(mid_smooth, 0.0, 1.0, 0.0, (double)max_mid), 0, max_mid);

    for (int j = 0; j < draw_mid; j++) {
      int left = half - 1 - j;
      int right = half + j;
      if (left >= BASS_LEDS && right < NUM_LEDS - BASS_LEDS) {
        CRGB c = ColorFromPalette(GreenPallete, 180, 200);
        leds[left] = c;
        leds[right] = c;
      }
    }

    // Treble sparkles: deterministic position sweeping across the mid section
    uint8_t step = 1 + (uint8_t) sound_analyzer->mapd(treble_smooth, 0.0, 1.0, 1.0, 5.0);
    sparkle_pos += sparkle_dir * step;
    if (sparkle_pos >= (NUM_LEDS - BASS_LEDS)) {
      sparkle_pos = NUM_LEDS - BASS_LEDS - 1;
      sparkle_dir = -1;
    } else if (sparkle_pos <= BASS_LEDS) {
      sparkle_pos = BASS_LEDS + 1;
      sparkle_dir = 1;
    }
    if (treble_smooth > 0.4f) {
      dots[sparkle_pos] = CRGB::WhiteSmoke;
      dots[NUM_LEDS - 1 - sparkle_pos] = CRGB::WhiteSmoke;
    }
    
    for (int i = BASS_LEDS; i < NUM_LEDS - BASS_LEDS; i++) {
      if (dots[i] != CRGB(0, 0, 0)) {
        leds[i] = dots[i];
      }
    }

    fadeToBlackBy(dots, NUM_LEDS, 25);

    FastLED.show();
  }  
}

void setup() {
  Serial.begin(115200);

  // LEDS
  FastLED.addLeds<WS2812B, LED_PIN, GRB>(leds, NUM_LEDS);
  FastLED.setBrightness(INIT_BRIGHTNESS);
  FastLED.clear(true);
  for (int i = 0; i < NUM_LEDS; i++) {
      leds[i] = ColorFromPalette(SunsetPallete, i);
  }
  fill_solid(dots, NUM_LEDS, CRGB::Black);
  FastLED.show();

  static const i2s_config_t i2s_config = {
    .mode = (i2s_mode_t) (I2S_MODE_MASTER | I2S_MODE_TX),
    .sample_rate = 44100,
    .bits_per_sample = (i2s_bits_per_sample_t) 16,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = 0, // default interrupt priority
    .dma_buf_count = 8,
    .dma_buf_len = 64,
    .use_apll = false
  };

  a2dp_sink.set_i2s_config(i2s_config);
  a2dp_sink.set_stream_reader(read_data_stream, true);
  a2dp_sink.start("SMARTLEDS");

  // BUFFERS
  int ring_buffer_size    = BUFFER_SIZE    * SAMPLES * sizeof(float);
  int stream_buffer_trigger = BUFFER_TRIGGER * SAMPLES * sizeof(float);

  // sample_buffer = xRingbufferCreate(ring_buffer_size, RINGBUF_TYPE_NOSPLIT);
  sample_buffer = xRingbufferCreateNoSplit(SAMPLES * sizeof(float), BUFFER_SIZE);

  if( sample_buffer == NULL ) {
    Serial.println("SAMPLE BUFFER NOT INITIALIZED");
  } else {
    Serial.println("SAMPLE BUFFER INITIALIZED");
  }

  blt_output_buffer = (float*) malloc(SAMPLES * sizeof(float));
  fft_input_buffer  = (float*) malloc(SAMPLES * BUFFER_TRIGGER * sizeof(float));

  xTaskCreatePinnedToCore(
    calculateFFT,
    "FFT",
    25000,
    NULL,
    1,
    NULL,
    1
  );
}

void loop() {
  vTaskDelete(NULL);
}

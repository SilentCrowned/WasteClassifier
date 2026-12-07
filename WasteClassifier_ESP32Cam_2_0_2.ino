/* Edge Impulse Arduino examples
 * Copyright (c) 2022 EdgeImpulse Inc.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

// These sketches are tested with 2.0.4 ESP32 Arduino Core
// https://github.com/espressif/arduino-esp32/releases/tag/2.0.4

/* Includes ---------------------------------------------------------------- */
#include <idiotbinmodel_inferencing.h>  // replace with your exported Edge Impulse library if renamed
#include "edge-impulse-sdk/dsp/image/image.hpp"
#include <HardwareSerial.h>

#include "esp_camera.h"

// Select camera model - find more camera models in camera_pins.h file here
// https://github.com/espressif/arduino-esp32/blob/master/libraries/ESP32/examples/Camera/CameraWebServer/camera_pins.h

//#define CAMERA_MODEL_ESP_EYE // Has PSRAM
#define CAMERA_MODEL_AI_THINKER  // Has PSRAM

#if defined(CAMERA_MODEL_ESP_EYE)
#define PWDN_GPIO_NUM -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 4
#define SIOD_GPIO_NUM 18
#define SIOC_GPIO_NUM 23

#define Y9_GPIO_NUM 36
#define Y8_GPIO_NUM 37
#define Y7_GPIO_NUM 38
#define Y6_GPIO_NUM 39
#define Y5_GPIO_NUM 35
#define Y4_GPIO_NUM 14
#define Y3_GPIO_NUM 13
#define Y2_GPIO_NUM 34
#define VSYNC_GPIO_NUM 5
#define HREF_GPIO_NUM 27
#define PCLK_GPIO_NUM 25

#elif defined(CAMERA_MODEL_AI_THINKER)
#define PWDN_GPIO_NUM 32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 0
#define SIOD_GPIO_NUM 26
#define SIOC_GPIO_NUM 27

#define Y9_GPIO_NUM 35
#define Y8_GPIO_NUM 34
#define Y7_GPIO_NUM 39
#define Y6_GPIO_NUM 36
#define Y5_GPIO_NUM 21
#define Y4_GPIO_NUM 19
#define Y3_GPIO_NUM 18
#define Y2_GPIO_NUM 5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM 23
#define PCLK_GPIO_NUM 22

#else
#error "Camera model not selected"
#endif

/* Arduino link (UART2) ----------------------------------------------------- */
// GPIO 16/17 can't be used on the AI-Thinker board (16 is wired to PSRAM,
// 17 is not broken out). GPIO 14/15 are free as long as the SD slot is unused.
// Wiring: ESP32 TX (14) -> Arduino RX, Arduino TX -> ESP32 RX (15), GND <-> GND.
// If the Arduino is 5V (Uno/Nano), put a voltage divider on Arduino TX -> ESP32 RX
// (e.g. 1k in series + 2k to GND) because the ESP32 pins are 3.3V only.
#define ARD_TX_PIN 14
#define ARD_RX_PIN 15
#define ARD_BAUD 9600  // must match Serial/SoftwareSerial.begin() on the Arduino

/* Sorting settings --------------------------------------------------------- */
#define CONFIDENCE_THRESHOLD 0.90f  // minimum score to accept a prediction
#define REQUIRED_STABLE_FRAMES 3    // same result this many frames in a row before sorting
#define DONE_TIMEOUT_MS 8000        // max wait for the Arduino to reply "DONE"

/* Global variables --------------------------------------------------------- */
HardwareSerial ArdSerial(2);

/* Constant defines -------------------------------------------------------- */
#define EI_CAMERA_RAW_FRAME_BUFFER_COLS 320
#define EI_CAMERA_RAW_FRAME_BUFFER_ROWS 240
#define EI_CAMERA_FRAME_BYTE_SIZE 3

/* Private variables ------------------------------------------------------- */
static bool debug_nn = false;  // Set this to true to see e.g. features generated from the raw signal
static bool is_initialised = false;
static uint8_t *snapshot_buf = nullptr;  // allocated once in setup(), reused every frame

// Stability tracking: a command is only sent after the same result repeats
static const char *last_cmd = nullptr;
static uint8_t stable_count = 0;

static camera_config_t camera_config = {
  .pin_pwdn = PWDN_GPIO_NUM,
  .pin_reset = RESET_GPIO_NUM,
  .pin_xclk = XCLK_GPIO_NUM,
  .pin_sscb_sda = SIOD_GPIO_NUM,
  .pin_sscb_scl = SIOC_GPIO_NUM,

  .pin_d7 = Y9_GPIO_NUM,
  .pin_d6 = Y8_GPIO_NUM,
  .pin_d5 = Y7_GPIO_NUM,
  .pin_d4 = Y6_GPIO_NUM,
  .pin_d3 = Y5_GPIO_NUM,
  .pin_d2 = Y4_GPIO_NUM,
  .pin_d1 = Y3_GPIO_NUM,
  .pin_d0 = Y2_GPIO_NUM,
  .pin_vsync = VSYNC_GPIO_NUM,
  .pin_href = HREF_GPIO_NUM,
  .pin_pclk = PCLK_GPIO_NUM,

  //XCLK 20MHz or 10MHz for OV2640 double FPS (Experimental)
  .xclk_freq_hz = 20000000,
  .ledc_timer = LEDC_TIMER_0,
  .ledc_channel = LEDC_CHANNEL_0,

  .pixel_format = PIXFORMAT_JPEG,  //YUV422,GRAYSCALE,RGB565,JPEG
  .frame_size = FRAMESIZE_QVGA,    //QQVGA-UXGA Do not use sizes above QVGA when not JPEG

  .jpeg_quality = 12,  //0-63 lower number means higher quality
  .fb_count = 1,       //if more than one, i2s runs in continuous mode. Use only with JPEG
  .fb_location = CAMERA_FB_IN_PSRAM,
  .grab_mode = CAMERA_GRAB_WHEN_EMPTY,
};

/* Function declarations ---------------------------------------------------- */
bool ei_camera_init(void);
void ei_camera_deinit(void);
bool ei_camera_capture(uint32_t img_width, uint32_t img_height, uint8_t *out_buf);
static int ei_camera_get_data(size_t offset, size_t length, float *out_ptr);
const char *label_to_command(const char *label);
void handle_prediction(const char *label, float score);
void send_command(const char *cmd);
bool wait_for_done(uint32_t timeout_ms);
void discard_stale_frame(void);
void halt_forever(const char *reason);
void restart_board(const char *reason);

/**
* @brief      Arduino setup function
*/
void setup() {
  Serial.begin(115200);
  ArdSerial.begin(ARD_BAUD, SERIAL_8N1, ARD_RX_PIN, ARD_TX_PIN);
  Serial.println("Edge Impulse Inferencing Demo");

  // PSRAM holds both the camera frame buffer and the snapshot buffer,
  // so check it before anything else
  if (!psramFound()) {
    halt_forever("No PSRAM found");
  }
  Serial.printf("PSRAM: %d bytes\n", ESP.getPsramSize());

  snapshot_buf = (uint8_t *)ps_malloc(EI_CAMERA_RAW_FRAME_BUFFER_COLS * EI_CAMERA_RAW_FRAME_BUFFER_ROWS * EI_CAMERA_FRAME_BYTE_SIZE);
  if (snapshot_buf == nullptr) {
    halt_forever("Failed to allocate snapshot buffer");
  }

  if (!ei_camera_init()) {
    restart_board("Failed to initialize camera");
  }
  ei_printf("Camera initialized\r\n");

  ei_printf("\nStarting continuous inference in 2 seconds...\n");
  ei_sleep(2000);
}

/**
* @brief      Get data and run inferencing
*/
void loop() {

  // instead of wait_ms, we'll wait on the signal, this allows threads to cancel us...
  if (ei_sleep(5) != EI_IMPULSE_OK) {
    return;
  }

  ei::signal_t signal;
  signal.total_length = EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT;
  signal.get_data = &ei_camera_get_data;

  if (!ei_camera_capture((size_t)EI_CLASSIFIER_INPUT_WIDTH, (size_t)EI_CLASSIFIER_INPUT_HEIGHT, snapshot_buf)) {
    ei_printf("Failed to capture image\r\n");
    return;
  }

  // Run the classifier
  ei_impulse_result_t result = { 0 };

  EI_IMPULSE_ERROR err = run_classifier(&signal, &result, debug_nn);
  if (err != EI_IMPULSE_OK) {
    ei_printf("ERR: Failed to run classifier (%d)\n", err);
    return;
  }

  // print the predictions
  ei_printf("Predictions (DSP: %d ms., Classification: %d ms., Anomaly: %d ms.): \n",
            result.timing.dsp, result.timing.classification, result.timing.anomaly);

  // Find the single best result this frame
  const char *best_label = nullptr;
  float best_score = 0.0f;

#if EI_CLASSIFIER_OBJECT_DETECTION == 1
  ei_printf("Object detection bounding boxes:\r\n");
  for (uint32_t i = 0; i < result.bounding_boxes_count; i++) {
    ei_impulse_result_bounding_box_t bb = result.bounding_boxes[i];
    if (bb.value == 0) {
      continue;
    }
    ei_printf("  %s (%f) [ x: %u, y: %u, width: %u, height: %u ]\r\n",
              bb.label,
              bb.value,
              bb.x,
              bb.y,
              bb.width,
              bb.height);

    if (bb.value > best_score) {
      best_score = bb.value;
      best_label = bb.label;
    }
  }
#else
  ei_printf("Predictions:\r\n");
  for (uint16_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
    const char *label = ei_classifier_inferencing_categories[i];
    float prob = result.classification[i].value;

    ei_printf("  %s: %.5f\r\n", label, prob);

    if (prob > best_score) {
      best_score = prob;
      best_label = label;
    }
  }
#endif

  // Print anomaly result (if it exists)
#if EI_CLASSIFIER_HAS_ANOMALY
  ei_printf("Anomaly prediction: %.3f\r\n", result.anomaly);
#endif

#if EI_CLASSIFIER_HAS_VISUAL_ANOMALY
  ei_printf("Visual anomalies:\r\n");
  for (uint32_t i = 0; i < result.visual_ad_count; i++) {
    ei_impulse_result_bounding_box_t bb = result.visual_ad_grid_cells[i];
    if (bb.value == 0) {
      continue;
    }
    ei_printf("  %s (%f) [ x: %u, y: %u, width: %u, height: %u ]\r\n",
              bb.label,
              bb.value,
              bb.x,
              bb.y,
              bb.width,
              bb.height);
  }
#endif

  handle_prediction(best_label, best_score);
}

/**
 * @brief   Map a model label to the command the Arduino understands.
 *          Returns nullptr for labels that should not trigger sorting,
 *          e.g. a "background"/"empty" class.
 */
const char *label_to_command(const char *label) {
  if (strcmp(label, "biodegradable") == 0) return "CMD-B";
  if (strcmp(label, "nonbiodegradable") == 0) return "CMD-NB";
  if (strcmp(label, "recyclable") == 0) return "CMD-R";
  if (strcmp(label, "specialwastes") == 0 || strcmp(label, "special") == 0) return "CMD-SW";
  return nullptr;
}

/**
 * @brief   Only sort once the same confident result repeats for
 *          REQUIRED_STABLE_FRAMES frames, then wait for the Arduino to finish.
 */
void handle_prediction(const char *label, float score) {
  const char *cmd = nullptr;
  if (label != nullptr && score >= CONFIDENCE_THRESHOLD) {
    cmd = label_to_command(label);
  }

  // Nothing confident, or an empty/background frame: reset the streak
  if (cmd == nullptr) {
    last_cmd = nullptr;
    stable_count = 0;
    return;
  }

  if (last_cmd != nullptr && strcmp(cmd, last_cmd) == 0) {
    stable_count++;
  } else {
    last_cmd = cmd;
    stable_count = 1;
  }

  ei_printf("  Candidate: %s (%u/%u)\r\n", label, (unsigned)stable_count, (unsigned)REQUIRED_STABLE_FRAMES);

  if (stable_count < REQUIRED_STABLE_FRAMES) {
    return;
  }

  send_command(cmd);

  if (wait_for_done(DONE_TIMEOUT_MS)) {
    ei_printf("Arduino finished sorting\r\n");
  } else {
    ei_printf("No DONE from Arduino within %u ms, continuing\r\n", (unsigned)DONE_TIMEOUT_MS);
  }

  // The next frame was captured before the item was moved, so drop it
  discard_stale_frame();

  last_cmd = nullptr;
  stable_count = 0;
}

/**
 * @brief   Send one command line to the Arduino
 */
void send_command(const char *cmd) {
  while (ArdSerial.available()) ArdSerial.read();  // drop any old replies
  Serial.printf("  Send: %s\n", cmd);
  ArdSerial.println(cmd);
  ArdSerial.flush();  // wait until the bytes have actually gone out
}

/**
 * @brief   Wait for the Arduino to send a "DONE" line, without blocking forever
 *
 * @retval  true if "DONE" arrived before the timeout
 */
bool wait_for_done(uint32_t timeout_ms) {
  char line[16];
  size_t len = 0;
  uint32_t start = millis();

  while (millis() - start < timeout_ms) {
    while (ArdSerial.available()) {
      char c = (char)ArdSerial.read();
      if (c == '\r') {
        continue;
      }
      if (c == '\n') {
        line[len] = '\0';
        if (strcmp(line, "DONE") == 0) {
          return true;
        }
        len = 0;  // some other line, keep waiting
      } else if (len < sizeof(line) - 1) {
        line[len++] = c;
      }
    }
    delay(5);
  }
  return false;
}

/**
 * @brief   With CAMERA_GRAB_WHEN_EMPTY the buffered frame can be old,
 *          so grab and throw away one frame after a long pause
 */
void discard_stale_frame(void) {
  camera_fb_t *fb = esp_camera_fb_get();
  if (fb) {
    esp_camera_fb_return(fb);
  }
}

/**
 * @brief   Stop permanently (hardware problem a restart won't fix)
 */
void halt_forever(const char *reason) {
  Serial.printf("FATAL: %s\n", reason);
  while (1) {
    ei_sleep(1000);
  }
}

/**
 * @brief   Restart the board after a short delay (for errors that may be temporary)
 */
void restart_board(const char *reason) {
  Serial.printf("FATAL: %s - restarting in 5 s\n", reason);
  delay(5000);
  ESP.restart();
}

/**
 * @brief   Setup image sensor & start streaming
 *
 * @retval  false if initialisation failed
 */
bool ei_camera_init(void) {

  if (is_initialised) return true;

#if defined(CAMERA_MODEL_ESP_EYE)
  pinMode(13, INPUT_PULLUP);
  pinMode(14, INPUT_PULLUP);
#endif

  //initialize the camera
  esp_err_t err = esp_camera_init(&camera_config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x\n", err);
    return false;
  }

  sensor_t *s = esp_camera_sensor_get();
  // initial sensors are flipped vertically and colors are a bit saturated
  if (s->id.PID == OV3660_PID) {
    s->set_vflip(s, 1);       // flip it back
    s->set_brightness(s, 1);  // up the brightness just a bit
    s->set_saturation(s, 0);  // lower the saturation
  }

#if defined(CAMERA_MODEL_M5STACK_WIDE)
  s->set_vflip(s, 1);
  s->set_hmirror(s, 1);
#elif defined(CAMERA_MODEL_ESP_EYE)
  s->set_vflip(s, 1);
  s->set_hmirror(s, 1);
  s->set_awb_gain(s, 1);
#endif

  is_initialised = true;
  return true;
}

/**
 * @brief      Stop streaming of sensor data
 */
void ei_camera_deinit(void) {

  //deinitialize the camera
  esp_err_t err = esp_camera_deinit();

  if (err != ESP_OK) {
    ei_printf("Camera deinit failed\n");
    return;
  }

  is_initialised = false;
  return;
}

/**
 * @brief      Capture, rescale and crop image
 *
 * @param[in]  img_width     width of output image
 * @param[in]  img_height    height of output image
 * @param[in]  out_buf       pointer to store output image
 *
 * @retval     false if not initialised, image captured, rescaled or cropped failed
 */
bool ei_camera_capture(uint32_t img_width, uint32_t img_height, uint8_t *out_buf) {
  bool do_resize = false;

  if (!is_initialised) {
    ei_printf("ERR: Camera is not initialized\r\n");
    return false;
  }

  camera_fb_t *fb = esp_camera_fb_get();

  if (!fb) {
    ei_printf("Camera capture failed\n");
    return false;
  }

  bool converted = fmt2rgb888(fb->buf, fb->len, PIXFORMAT_JPEG, out_buf);

  esp_camera_fb_return(fb);

  if (!converted) {
    ei_printf("Conversion failed\n");
    return false;
  }

  if ((img_width != EI_CAMERA_RAW_FRAME_BUFFER_COLS)
      || (img_height != EI_CAMERA_RAW_FRAME_BUFFER_ROWS)) {
    do_resize = true;
  }

  if (do_resize) {
    ei::image::processing::crop_and_interpolate_rgb888(
      out_buf,
      EI_CAMERA_RAW_FRAME_BUFFER_COLS,
      EI_CAMERA_RAW_FRAME_BUFFER_ROWS,
      out_buf,
      img_width,
      img_height);
  }

  return true;
}

static int ei_camera_get_data(size_t offset, size_t length, float *out_ptr) {
  // we already have a RGB888 buffer, so recalculate offset into pixel index
  size_t pixel_ix = offset * 3;
  size_t pixels_left = length;
  size_t out_ptr_ix = 0;

  while (pixels_left != 0) {
    // Swap BGR to RGB here
    // due to https://github.com/espressif/esp32-camera/issues/379
    out_ptr[out_ptr_ix] = (snapshot_buf[pixel_ix + 2] << 16) + (snapshot_buf[pixel_ix + 1] << 8) + snapshot_buf[pixel_ix];

    // go to the next pixel
    out_ptr_ix++;
    pixel_ix += 3;
    pixels_left--;
  }
  // and done!
  return 0;
}

#if !defined(EI_CLASSIFIER_SENSOR) || EI_CLASSIFIER_SENSOR != EI_CLASSIFIER_SENSOR_CAMERA
#error "Invalid model for current sensor"
#endif

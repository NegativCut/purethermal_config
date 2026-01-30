# This work is licensed under the MIT license.
# Copyright (c) 2013-2024 OpenMV LLC. All rights reserved.
# https://github.com/openmv/openmv/blob/master/LICENSE
#
# Pure Thermal Example Script
#
# Thanks for buying the Pure Thermal OpenMV! This example script shows
# off thermal video overlay onto the color camera image and driving
# the attached LCD screen and HDMI output.

import csi
import image
import time
import display
import math
import tfp410
from machine import I2C
from vl53l1x import VL53L1X


# Display mode
SHOW_COLOR_FEED = True      # True = thermal overlay on color, False = thermal only
COLOR_GRAYSCALE = False     # True = grayscale color camera, False = RGB565
THERMAL_PALETTE = image.PALETTE_IRONBOW  # Options: PALETTE_IRONBOW, PALETTE_RAINBOW, PALETTE_GRAYSCALE
ENABLE_AUTOFOCUS = True     # Enable ToF-triggered autofocus

# Color Tracking Thresholds (Grayscale Min, Grayscale Max)
threshold_list = [(200, 255)]

# Blob detection settings
BLOB_MIN_PERCENT = 0.01      # Minimum blob size as % of image (lower = detect smaller/distant objects)

# Set the target temp range here
min_temp_in_celsius = 20.0
max_temp_in_celsius = 50.0

# Parallax correction parameters
BASELINE_X_MM = 13.5        # horizontal separation between sensors
BASELINE_Y_MM = 5.0         # vertical separation between sensors
HFOV_DEG = 70.0             # OV5640 horizontal field of view in degrees
MIN_DISTANCE_MM = 10        # minimum valid ToF reading
MAX_DISTANCE_MM = 4000      # maximum valid ToF reading
TOF_SMOOTHING = 0.3         # EMA filter (0.1 = very smooth/slow, 1.0 = no smoothing)

# Initialize color camera
try:
    csi0 = csi.CSI(cid=csi.OV5640)
    csi0.reset()
    csi0.pixformat(csi.GRAYSCALE if COLOR_GRAYSCALE else csi.RGB565)
    csi0.framesize(csi.VGA)
    time.sleep_ms(50)
    print("OV5640: OK (%s)" % ("Grayscale" if COLOR_GRAYSCALE else "RGB565"))
except Exception as e:
    raise Exception("OV5640 camera init failed: %s" % e)

# Initialize thermal camera
try:
    csi1 = csi.CSI(cid=csi.LEPTON)
    csi1.reset(hard=False)
    csi1.pixformat(csi.GRAYSCALE)
    csi1.framesize(csi.QVGA)
    # Enables exact temperature measurments from the flir lepton.
    # The second argument turns high gain mode on for high temp reading.
    csi1.ioctl(csi.IOCTL_LEPTON_SET_MODE, True, False)
    csi1.ioctl(csi.IOCTL_LEPTON_SET_RANGE, min_temp_in_celsius, max_temp_in_celsius)
    print("Lepton: OK")
except Exception as e:
    raise Exception("Lepton thermal sensor init failed: %s" % e)

print(
    "Lepton Res (%dx%d)"
    % (
        csi1.ioctl(csi.IOCTL_LEPTON_GET_WIDTH),
        csi1.ioctl(csi.IOCTL_LEPTON_GET_HEIGHT),
    )
)

print(
    "Radiometry Available: "
    + ("Yes" if csi1.ioctl(csi.IOCTL_LEPTON_GET_RADIOMETRY) else "No")
)

fir_img = image.Image(csi1.width(), csi1.height(), image.GRAYSCALE)
time.sleep_ms(50)

# Initialize display
try:
    lcd = display.RGBDisplay(framesize=display.FWVGA, refresh=60)
    lcd.backlight(True)
    hdmi = tfp410.TFP410()
    time.sleep_ms(50)
    print("Display: OK")
except Exception as e:
    raise Exception("Display init failed: %s" % e)

# Initialize ToF sensor for parallax correction (optional)
tof = None
tof_available = False
try:
    i2c = I2C(2)  # I2C bus 2
    tof = VL53L1X(i2c)
    tof_available = True
    print("ToF VL53L1X: OK")
except Exception as e:
    print("ToF VL53L1X: Not available (%s) - parallax correction disabled" % e)

alpha_pal = image.Image(256, 1, image.GRAYSCALE)
for i in range(256):
    alpha_pal[i] = int(math.pow((i / 255), 2) * 255)

to_min = None
to_max = None


def map_g_to_temp(g):
    return (
        (g * (max_temp_in_celsius - min_temp_in_celsius)) / 255.0
    ) + min_temp_in_celsius


# Kickstart thermal camera capture.
csi1.snapshot(update=False, blocking=True, image=fir_img)

# Autofocus state
last_af_distance = 0
AF_TRIGGER_THRESHOLD = 10  # Re-trigger AF when distance changes by this much (mm)
af_supported = False

# ToF smoothing state
smoothed_distance = 0

if ENABLE_AUTOFOCUS:
    try:
        csi0.ioctl(csi.IOCTL_TRIGGER_AUTO_FOCUS)
        af_supported = True
        print("Autofocus: Enabled")
    except:
        print("Autofocus: Not supported")

while True:
    if SHOW_COLOR_FEED:
        img = csi0.snapshot()
    else:
        img = csi0.snapshot()
        img.clear()

    # Capture the thermal image without blocking.
    csi1.snapshot(update=False, blocking=False, image=fir_img)

    # Get distance for parallax correction
    raw_distance = 0
    if tof_available:
        try:
            raw_distance = tof.read()
        except:
            pass  # Use fallback distance if read fails

    # Apply EMA smoothing to reduce jitter
    if smoothed_distance == 0:
        smoothed_distance = raw_distance  # Initialize on first reading
    else:
        smoothed_distance = TOF_SMOOTHING * raw_distance + (1 - TOF_SMOOTHING) * smoothed_distance
    distance_mm = int(smoothed_distance)

    # Trigger autofocus when distance changes significantly (use raw for faster response)
    if af_supported and abs(raw_distance - last_af_distance) > AF_TRIGGER_THRESHOLD:
        try:
            csi0.ioctl(csi.IOCTL_TRIGGER_AUTO_FOCUS)
        except:
            pass  # Ignore autofocus errors
        last_af_distance = raw_distance

    # Calculate focal length in pixels from image width and FOV
    focal_length_px = (img.width() / 2) / math.tan(math.radians(HFOV_DEG / 2))

    # Calculate parallax offset (with bounds)
    # Negative offset shifts thermal overlay left/up to align with color image
    if MIN_DISTANCE_MM < distance_mm < MAX_DISTANCE_MM:
        offset_x = -int((BASELINE_X_MM * focal_length_px) / distance_mm)
        offset_y = -int((BASELINE_Y_MM * focal_length_px) / distance_mm)
    else:
        offset_x = 0  # fallback for out-of-range readings
        offset_y = 0

    fir_img_size = fir_img.width() * fir_img.height()
    blob_threshold = int(fir_img_size * BLOB_MIN_PERCENT / 100)

    # Find IR Blobs
    blobs = fir_img.find_blobs(threshold_list,
                               pixels_threshold=blob_threshold,
                               area_threshold=blob_threshold,
                               merge=False)

    # Collect stats into a list of tuples
    blob_stats = []
    for b in blobs:
        blob_stats.append(
            (b.rect(), map_g_to_temp(fir_img.get_statistics(
                thresholds=threshold_list, roi=b.rect()
            ).mean()))
        )

    x_scale = img.width() / fir_img.width()
    y_scale = img.height() / fir_img.height()
    if SHOW_COLOR_FEED:
        img.draw_image(fir_img, offset_x, offset_y, x_scale=x_scale, y_scale=y_scale,
                       color_palette=THERMAL_PALETTE,
                       alpha_palette=alpha_pal,
                       hint=image.BICUBIC)
    else:
        img.draw_image(fir_img, offset_x, offset_y, x_scale=x_scale, y_scale=y_scale,
                       color_palette=THERMAL_PALETTE,
                       hint=image.BICUBIC)

    # Draw crosses at blob centers
    for b in blobs:
        img.draw_cross(int(b.cx() * x_scale) + offset_x, int(b.cy() * y_scale) + offset_y)

    for blob_stat in blob_stats:
        label_x = max(0, int((blob_stat[0][0] * x_scale) + 4) + offset_x)
        label_y = max(0, int((blob_stat[0][1] * y_scale) + 1) + offset_y)
        img.draw_string(label_x, label_y, '%.2f C' % blob_stat[1], mono_space=False, scale=2)

    # Display ToF distance info in top-left corner
    if MIN_DISTANCE_MM < distance_mm < MAX_DISTANCE_MM:
        dist_str = 'Dist: %d mm' % distance_mm
    else:
        dist_str = 'Dist: --'
    img.draw_string(5, 5, dist_str, color=(255, 255, 255), mono_space=False, scale=2)

    lcd.write(img, hint=(
        image.BILINEAR | image.CENTER | image.SCALE_ASPECT_KEEP
    ))

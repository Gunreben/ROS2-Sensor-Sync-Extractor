# ROS2 Sensor Sync Extractor

A ROS2 package that joins NovAtel BESTPOS messages with camera images based on timestamp proximity and saves synchronized pairs.

## What This Package Does

- Subscribes to `/zed/zed_node/left_raw/image_raw_color/compressed` (25Hz) and `/novatel/oem7/bestpos` (10Hz)
- Finds the nearest image timestamp to each BESTPOS message within a configurable pairing window
- Saves synchronized image-GPS pairs to disk with metadata index

## Usage

### Basic Run
```bash
# Source your workspace
source /home/gunreben/ros2_ws/install/setup.bash

# Run with default parameters
ros2 run sensor_sync_extractor extract_bestpos_images_node
```

### With Custom Parameters
```bash
ros2 run sensor_sync_extractor extract_bestpos_images_node --ros-args \
  -p output_dir:=/path/to/output \
  -p image_topic:=/zed/zed_node/left_raw/image_raw_color/compressed \
  -p bestpos_topic:=/novatel/oem7/bestpos \
  -p pair_window_sec:=0.2 \
  -p image_format:=jpg \
  -p max_image_buffer:=1000 \
  -p use_wall_clock:=false \
  -p save_all_images:=false
```

## Important Notes

**⚠️ Time Offset Issue**: You may need to tune time offsets due to clock domain differences between sensors. The default pairing window of 50ms may not be sufficient - you might need 200ms+ or use the time offset parameters.

**Clock Synchronization**: ZED camera and NovAtel GNSS often use different clock domains, causing timestamp offsets of hundreds of milliseconds.

## Your Specific Setup

### Input Rosbags Location
```
/mnt/Lo/schard/rosbags/straight/rosbag2_2025_08_11-19_20_47/{num_mcap}
```

### Output Extraction Location
```
/mnt/Lo/schard/extraction/straight/rosbag2_2025_08_11-19_20_47/{num_mcap}
```

### Example Run Command for Your Setup
```bash
# For a specific mcap file
ros2 run sensor_sync_extractor extract_bestpos_images_node --ros-args \
  -p output_dir:=/mnt/Lo/schard/extraction/straight/rosbag2_2025_08_11-19_20_47/001 \
  -p pair_window_sec:=0.2 \
  -p image_format:=jpg
```

## Output Structure

```
output_dir/
├── images/           # Saved image files (timestamp.nanoseconds.jpg)
└── meta/
    └── bestpos_image_index.tsv  # TSV with timestamp, lat, lon, image_path, diff_ms
```

## Parameters

- `output_dir`: Where to save extracted data
- `image_topic`: Camera topic to subscribe to
- `bestpos_topic`: GNSS topic to subscribe to  
- `pair_window_sec`: Time window for pairing (default: 0.05s, you may need 0.2s+)
- `image_format`: 'jpg' or 'png'
- `max_image_buffer`: Max images to buffer in memory
- `use_wall_clock`: Use system time instead of ROS time
- `save_all_images`: Save every image immediately (not just paired ones)

## Troubleshooting

If you're getting poor pairing results:
1. Increase `pair_window_sec` to 0.2 or higher
2. Check if timestamps are in the same clock domain
3. Consider adding time offset parameters to compensate for clock differences
4. Verify your rosbag has both topics with reasonable timestamps

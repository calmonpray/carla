# Livox CSV Patterns

Place Livox scan pattern files in this directory when using the default
`sensor.lidar.livox_avia` configuration.

Default lookup path:

`Unreal/CarlaUE4/LivoxCsv/avia.csv`

Expected CSV format:

```csv
time,azimuth,zenith,line
0.000000,0.123,89.456,0
0.000004,0.127,89.460,1
```

Notes:

- `time` is the sample timestamp inside one pattern cycle
- `azimuth` is in degrees
- `zenith` is in degrees and converted to `elevation = zenith - 90`
- `line` is written to the Livox point cloud `line` field

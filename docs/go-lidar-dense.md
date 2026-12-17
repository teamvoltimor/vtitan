# RPLIDAR Dense Mode framing

`src/go/pkg/driver/lidar/frame_dense.go` decodes the RPLIDAR Express Scan
"Dense Mode" protocol, the legacy/default Express capsule format ("Express
Scan (EXPRESS_SCAN) Request and Response" / "Dense Mode", protocol doc rev
2.8, pp. 18-23). It does zero I/O, the same split as `frame_classic.go`.

## Why Dense and not classic

This is the mode the robot's Python stack actually validated on hardware:
`sllidar_ros2`'s default `scan_mode="Standard"` always routes through
`drv->startScanExpress` (see `sllidar_node.cpp`'s `work_loop`: the
`scan_mode.empty()` branch, the only one that calls the classic
`drv->startScan`, is never taken when `scan_mode` is set), never the classic
5-byte SCAN packets `frame_classic.go` decodes. Classic mode's range decode
reads too large versus known distances on this exact C1 unit, while the
Python/Dense path reads correctly (see `adr:0080-lidar-mount-and-scan-plane`),
so this is the mode to prefer.

## Why only the legacy Dense request

`GET_LIDAR_CONF` is a separate, unimplemented request/response pair. The
legacy Dense request (`working_mode=0`, Figure 4-11's note: "When set to 0,
this command is a legacy version express scan request") is the simplest mode
that exercises the same capsuled wire format Python's "Standard" mode
resolves to on this hardware family.

## One-packet lookback

Unlike classic mode, a Dense response packet carries only its first sample's
angle (`start_angle_q6`); the other 39 samples' angles are linearly
interpolated between this packet's start angle and the following packet's
(Figure 4-17), so decoding one packet's samples requires the next packet to
already be read. `DenseSerialDriver.readScan` (`driver_dense.go`) carries
that one-packet lookback across Read calls, mirroring `ClassicSerialDriver`'s
first-Point carryover in `frame_classic.go`/`driver_classic.go`.

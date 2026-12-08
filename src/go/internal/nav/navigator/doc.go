// Package navigator is the composition root of the navigation stack: the Go
// port of CoreNavigator and the EscapeRecovery mixin from the Python package.
//
// Navigator.Step is one control tick: fetch pose, classify the corridor,
// record the pose trail, continue or trigger an escape, detect stuck, count
// laps, refresh sign lanes, advance past passed waypoints, read the LIDAR,
// pick a lookahead and steering target, route it through SignRouter, then run
// the speed ladder and publish.
//
// See docs/go-navigator.md for the escape rules and the full tick order.
package navigator

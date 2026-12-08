// Package boardloop is the actuation board's control loop for a
// microcontroller board: the boardlink session with the Pi 5 and the command
// failsafe, with every piece of hardware behind a small interface so the loop
// runs, and is tested, on the host.
//
// Until it is configured it repeats Hello, never writes the servo (the pulse
// range is unknown yet) and never connects the drive. Once configured it
// applies commands by the same rules as internal/node/motor: a non-finite
// command is rejected, steering is written before drive, and a stream silent
// for Config.CommandTimeoutMS stops the drive and centers the steering once.
// Step owns all timing: the firmware calls it in a tight loop with the time
// since boot.
//
// See docs/go-boardloop.md for the session protocol in full.
package boardloop

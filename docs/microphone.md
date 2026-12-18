# Local measurement microphone

On Linux, `record_microphone SESSION --seconds 30` selects a single E-UR20
by USB ID and checks the native ALSA mode, capture switch and gain. It
requires an unused SESSION/microphone directory. It leaves gain and mute
unchanged. The existing on-demand microphone node still serves live FLAC
blocks. Both ALSA inputs wait for complete 20 ms packets before a read.
A shorter hardware read retains its actual sample count.

audio.pcm contains mono 48 kHz signed little-endian 16-bit samples.
audio.jsonl records sample offset, count, the first sample's estimated
Unix nanoseconds and ALSA query span. The estimate subtracts read and
unread frames from the midpoint of the delay query. It cannot correct
an unknown USB device delay. Check audio.json for gain, elapsed duration
and any capture error before comparing recordings. A failed capture
leaves the original samples in place.

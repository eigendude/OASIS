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

## Offline review

Install FLAC and FFmpeg. Use `train_acoustics SESSION NEW_REPORT` to write
a listening copy, spectral fingerprint, time-aligned features, correlations
and interactive playback. Use `--archive` with a new output path to copy
a closed PCM session's microphone directory as native FLAC. Keep the
originals. The archival command compares the entire decode and hashes
both the index and metadata. Existing archives with a digest are checked
on read. Unindexed or truncated samples are rejected.

The optional samples.jsonl contains archived topic, message and receipt
time. Pass `--samples FILE` for a separate export. Acoustic windows
use nearby measurements within 100 ms. Panel velocity requires adjacent
calibrated exposures. Air readings in air-*.jsonl supply key, value,
unit, stamp_ns, optional valid and ttl_s. Only preceding unexpired readings
enter features.csv. Omit ttl_s for exact timestamp matches only.

The listening copy aligns to the camera clock and leaves detected gaps
silent. Spectra use contiguous original samples. Compare the same gain,
placement and direction. Levels are digital dBFS. The PWM band tracks
electrical excitation. A tone alone cannot establish shaft movement or
motor condition. L120's native FLAC replay yielded 617,280 verified
samples and 398 spectral windows. Without a samples export its motion
state remains unknown.

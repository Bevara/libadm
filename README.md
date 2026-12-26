# libadm
This filter renders in stereo the WAV, RF64 and BW64 files that describe their channels with the Audio Definition Model (ITU-R BS.2076): moving objects, loudspeaker beds and sound fields, as ITU-R BS.2127 says. A WAV file without description is mixed from its loudspeakers.

## What it does

The Audio Definition Model (ADM) is how broadcasters and studios exchange
immersive sound. The file is a WAV file, often of the 64-bit kind called BW64: it
holds the sounds one by one, not mixed, and an XML text that says what each is -
an object with its path around the listener, the loudspeaker of a bed, a component
of an ambisonics sound field. A Dolby Atmos master exported as "ADM BWF" is one.

The filter mixes them for two loudspeakers:

- [libadm](https://github.com/ebu/libadm), of the European Broadcasting Union,
  reads the description;
- [libear](https://github.com/ebu/libear), of the EBU too, computes the gains;
- `adm_render.cpp` reads the file, follows the gains in time, and does what
  libear leaves out: objects placed in a room (cartesian coordinates), their
  divergence, their lock to a loudspeaker, positions held at the edges of the
  screen;
- `dec_adm.c` talks to the session. It sends the sound about a second at a time.

A limiter holds back the passages that would clip. Mono and stereo WAV files
without description come out unchanged; samples may be PCM or G.711.

```html
<audio is="universal-audio_1" src="sound.bw64" using="mm_solver_minimal_1.0.9"
       with="libadm_1" controls></audio>
```

Most of these files are named `.wav`. Add `rfpcm_1` for them:

```html
<audio is="universal-audio_1" src="sound.wav" using="mm_solver_minimal_1.0.9"
       with="libadm_1;rfpcm_1" controls></audio>
```

## Limits

- Stereo only, whatever the file was made for.
- The first programme of the file is played, with its first choice when it offers
  several.
- Not applied: the zones that an object must keep out of, and the scaling of a
  picture's sounds to another screen. Channels coded as a matrix (mid and side)
  are left out, with a message.
- Binaural channels are played as they are.
- The whole file is kept in memory.

## Verification

Against the [EBU ADM Renderer](https://github.com/ebu/ebu_adm_renderer), the
reference of ITU-R BS.2127, on files drawn at random:

| Signals | Result |
|---|---|
| objects in polar coordinates, with size, diffuseness, divergence, lock, screen edges | the same, 2e-7 of full scale apart at most |
| objects in a room, with size, divergence, lock | the same, 1e-7 apart at most |
| loudspeakers, named or placed, and the beds of the common definitions | the same, 4e-7 apart at most |
| sound fields of orders 1 to 3 | the same, 2e-7 apart at most |
| the module, on the three test signals | 1 unit of 32768 apart at most |
| 7,600 damaged files | no error from the address and undefined behaviour sanitizers |

It differs from the reference on purpose where the reference refuses a file or
ignores what BS.2076 has added since: the gain, mute and position offset of an
object are applied, and a block that lasts too long is shortened.

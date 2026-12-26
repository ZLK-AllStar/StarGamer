"""Run the firmware queue and guarded writes against a simulated circular DMA."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
player = (ROOT / "Media/Player.c").read_text()
driver = (ROOT / "BSP/i2s.c").read_text()


def span(source, start, end):
    i = source.index(start)
    return source[i:source.index(end, i + len(start))]


code = r"""
#include <assert.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
typedef unsigned char u8;
typedef unsigned int u32;
#define PLAYER_AUDIO_LOG(...) ((void)0)
#define __DMB() ((void)0)
#define osThreadFlagsGet() 0U
#define PLAYER_STATE_PLAYING 1
#define PLAYER_CODEC_READ_EOF 1
#define SPI_I2SCFGR_I2SE 1
#define AUDIO_CARD_MAX_VOLUME 100U
static struct {u32 NDTR;} stream;
static struct {typeof(stream) *Instance;} tx = {&stream};
static struct {u32 I2SCFGR;} spi;
static struct {typeof(tx) *hdmatx; typeof(spi) *Instance;} hi2s3 = {&tx, &spi};
static struct {u32 late_write_count;} audio_card_stats;
static u8 audio_card_opened = 1;
static u8 dma[9216];
static struct {
  u32 WAV_PLAY_BUFF_SIZE, pkg_size, sample, volume, sample_bits, channels;
  u8 *wav_buffer;
} apif = {4608,4608,44100,100,16,2,dma};
static u32 s_player_state, s_player_position_seconds, s_player_seek_pending;
static u32 s_player_codec_read_count, s_player_codec_read_max_ticks, s_player_write_max_ticks;
static u32 ticks, produced, consumed, limit, stall, next_half;
static u32 osKernelGetTickCount(void) {return ticks;}
static int read_frame(void *, const u8 **, u32 *);
static u32 player_codec_position(void) {return produced;}
static struct {
  int (*read_pcm)(void *, const u8 **, u32 *);
  void *context;
  u32 package_size;
} s_player_codec = {read_frame, NULL, 4608};
"""
code += span(driver, "static int16_t audio_card_read_le16", "static void audio_card_note_udr")
code += span(driver, "static u8 audio_card_dma_active_index", "static int audio_card_start_dma")
code += span(driver, "static u8 audio_card_can_refill", "int audio_card_write_silence")
code += span(player, "#define EVENT_HALF_DMA", "static osThreadId_t s_player_task_handle")
code += span(player, "#define PLAYER_QUEUE_DEPTH", "static osThreadId_t s_feed_task")
code += span(player, "static void player_update_max", "static void player_reset_audio_stats")
code += span(player, "static int player_prefetch(void)", "static void audio_feeder(")
code += r"""
static u8 buffer[PLAYER_QUEUE_DEPTH * 4608U];

static int step(void)
{
  u8 index = next_half;
  next_half ^= 1U;
  stream.NDTR = index ? 4608U : 2304U;
  u32 prior = s_feed.tail;
  int result = player_output_frame(index, 1U);
  if(prior != s_feed.tail)
  {
    u32 id;
    memcpy(&id, dma + index * 4608U, sizeof(id));
    assert(id == ++consumed);
  }
  return result;
}

static int read_frame(void *context, const u8 **pcm, u32 *bytes)
{
  static u32 frame[1152];
  (void)context;
  if(produced == 10 || produced == 100)
  {
    /* DMA continues at 1152 stereo frames per half while producer waits. */
    for(u32 n = 1; n * 1152000U <= stall * 44100U; ++n)
      assert(step() == 0);
    ticks += stall;
  }
  frame[0] = ++produced;
  *pcm = (u8 *)frame;
  *bytes = produced == limit ? 4U : 4608U;
  return produced == limit;
}

static void run(u32 count, u32 delay)
{
  spi.I2SCFGR = 0;
  s_player_state = produced = next_half = s_feed_empty = s_feed_skipped = 0;
  limit = count;
  stall = delay;
  s_feed.data = buffer;
  assert(player_prime_audio() == 0);
  consumed = count < 2U ? count : 2U;
  assert(s_player_position_seconds == consumed);
  s_player_state = spi.I2SCFGR = 1;
  if(count > 10U)
  {
    u32 tail = s_feed.tail;
    stream.NDTR = 4608;
    assert(player_output_frame(0, 1) == 0);
    stream.NDTR = 30;
    assert(player_output_frame(0, 1) == 0);
    assert(s_feed_skipped == 2 && s_feed.tail == tail);
  }
  for(u32 n = 0; n < count + 100; ++n)
  {
    int result = step();
    if(result == 1) break;
    assert(result == 0 && player_prefetch() == 0);
  }
  assert(s_feed.drain == 0 && s_feed.eof && consumed == count);
  assert((delay > 250U) == (s_feed_empty > 0));
  assert(audio_card_stats.late_write_count == 0);
  printf("%u frames, stall %u ms, empty %u, ordered output OK\n", count, delay, s_feed_empty);
}

int main(void)
{
  run(5080, 86);
  run(9764, 86);
  run(125, 320);
  run(1, 0);
  run(2, 0);
  run(7, 0);
  return 0;
}
"""
with tempfile.TemporaryDirectory() as folder:
    source = Path(folder) / "player.c"
    exe = source.with_suffix(".exe")
    source.write_text(code)
    subprocess.run(["gcc", "-std=gnu11", "-O2", str(source), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)

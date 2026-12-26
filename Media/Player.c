#include "Player.h"
#include "Player_Codec.h"
#include "Player_MP3.h"
#include "Player_WAV.h"

#include "FreeRTOS.h"
#include "Malloc.h"
#include "System_Status.h"
#include "i2s.h"
#include "shell.h"
#include "shell_support.h"
#include "task.h"

#include <string.h>

extern Shell shell;

#define PLAYER_AUDIO_LOG(...) \
  System_DebugLogPrint(SYSTEM_DEBUG_LOG_AUDIO, __VA_ARGS__)

typedef StaticTask_t osStaticThreadDef_t;

#define EVENT_HALF_DMA       (1U << 0)
#define EVENT_OVER_DMA       (1U << 1)
#define EVENT_STOP_PLAYER     (1U << 2)
#define EVENT_SEEK_PLAYER     (1U << 3)
#define EVENT_PAUSE_PLAYER    (1U << 4)
#define EVENT_RESUME_PLAYER   (1U << 5)
#define EVENT_DMA_EMPTY       (EVENT_HALF_DMA | EVENT_OVER_DMA)
#define EVENT_FEED_UPDATE     (1U << 6)
#define EVENT_PLAYER_WAIT     (EVENT_FEED_UPDATE | EVENT_STOP_PLAYER | EVENT_PAUSE_PLAYER | EVENT_SEEK_PLAYER)
#define EVENT_PAUSE_WAIT      (EVENT_RESUME_PLAYER | EVENT_STOP_PLAYER | EVENT_SEEK_PLAYER)
#define PLAYER_PATH_SIZE      256U
#define PLAYER_TASK_STACK_SIZE (3072U * sizeof(u32))
#define PLAYER_CLEANUP_DELAY_TICKS 2U

static osThreadId_t s_player_task_handle;
static FIL s_player_file;
static u8 s_player_file_opened;
static Player_Codec_Handle_t s_player_codec;
static volatile Player_State_t s_player_state = PLAYER_STATE_IDLE;
static volatile u32 s_player_task_exit_tick;
static volatile u32 s_player_task_stack_space;
static volatile u32 s_player_codec_read_count;
static volatile u32 s_player_codec_read_max_ticks;
static volatile u32 s_player_write_max_ticks;
static volatile u32 s_player_dma_both_event_count;
static volatile u32 s_player_position_seconds;
static volatile u16 s_player_seek_position;
static volatile u32 s_player_seek_request_id;
static volatile u32 s_player_seek_processed_id;
static volatile u8 s_player_seek_pending;
static volatile u8 s_player_seekable;
static Player_Info_t s_player_info;
static TCHAR s_player_path[PLAYER_PATH_SIZE];

static osStaticThreadDef_t s_player_task_control_block;
static osThreadAttr_t s_player_task_attr =
{
  .name = "WaveDataTransmitTask",
  .cb_mem = &s_player_task_control_block,
  .cb_size = sizeof(s_player_task_control_block),
  .stack_mem = NULL,
  .stack_size = PLAYER_TASK_STACK_SIZE,
  .priority = (osPriority_t)osPriorityHigh2,
};

#define PLAYER_QUEUE_DEPTH 8U

typedef struct Player_Frame
{
  u32 bytes;
  u32 position;
  u8 last;
} Player_Frame_t;

/* Single writer per cursor. Only reset with DMA stopped and feeder blocked. */
typedef struct Player_Feed
{
  Player_Frame_t frames[PLAYER_QUEUE_DEPTH];
  u8 *data;
  volatile u32 head;
  volatile u32 tail;
  volatile u32 sequence;
  u32 serviced;
  volatile int result;
  volatile u8 eof;
  u8 drain;
} Player_Feed_t;

static Player_Feed_t s_feed;
static volatile u32 s_feed_empty;
static volatile u32 s_feed_missed;
static volatile u32 s_feed_skipped;
static volatile u32 s_feed_low;
static osThreadId_t s_feed_task;
static osStaticThreadDef_t s_feed_cb;
static osThreadAttr_t s_feed_attr =
{
  .name = "MusicFeed",
  .cb_mem = &s_feed_cb,
  .cb_size = sizeof(s_feed_cb),
  .stack_size = 2048U,
  .priority = osPriorityHigh3,
};

static void WaveDataTransmitTask(void *argument);
static u32 player_position_from_permille(u16 position);
static void player_set_position_from_permille(u16 position);
static void player_complete_seek(u32 request_id);
static int player_prime_audio(void);
static int player_seek_and_prime(u8 keep_paused);

static void player_update_max(volatile u32 *target, u32 value)
{
  if(value > *target)
  {
    *target = value;
  }
}

static void player_reset_audio_stats(void)
{
  s_player_codec_read_count = 0U;
  s_player_codec_read_max_ticks = 0U;
  s_player_write_max_ticks = 0U;
  s_player_dma_both_event_count = 0U;
  s_feed_empty = 0U;
  s_feed_missed = 0U;
  s_feed_skipped = 0U;
  s_feed_low = PLAYER_QUEUE_DEPTH;
  audio_card_reset_stats();
  Player_MP3_ResetStats();
}

static u32 player_codec_position(void)
{
  u32 position = 0U;

  if(s_player_codec.tell_seconds != NULL && s_player_codec.context != NULL)
  {
    position = s_player_codec.tell_seconds(s_player_codec.context);
  }
  if(s_player_info.duration_seconds != 0U &&
     position > s_player_info.duration_seconds)
  {
    position = s_player_info.duration_seconds;
  }

  return position;
}

static u32 player_position_from_permille(u16 position)
{
  u32 seconds;

  if(s_player_info.duration_seconds == 0U)
  {
    return 0U;
  }

  if(position >= 1000U)
  {
    return s_player_info.duration_seconds;
  }

  seconds = (s_player_info.duration_seconds / 1000U) * (u32)position;
  seconds += ((s_player_info.duration_seconds % 1000U) * (u32)position) / 1000U;
  if(seconds > s_player_info.duration_seconds)
  {
    seconds = s_player_info.duration_seconds;
  }

  return seconds;
}

static void player_set_position_from_permille(u16 position)
{
  s_player_position_seconds = player_position_from_permille(position);
  __DMB();
}

static void player_complete_seek(u32 request_id)
{
  __DMB();
  if(s_player_seek_request_id == request_id)
  {
    s_player_seek_pending = 0U;
    __DMB();
  }
}

static u8 player_copy_path(TCHAR *dst, u32 dst_size, const TCHAR *src)
{
  u32 i;

  if(dst == NULL || dst_size == 0U || src == NULL)
  {
    return 0U;
  }

  for(i = 0U; i < dst_size - 1U; i++)
  {
    dst[i] = src[i];
    if(src[i] == '\0')
    {
      return 1U;
    }
  }

  dst[dst_size - 1U] = '\0';
  return 0U;
}

static TCHAR player_ascii_lower(TCHAR value)
{
  if(value >= (TCHAR)'A' && value <= (TCHAR)'Z')
  {
    return (TCHAR)(value + ((TCHAR)'a' - (TCHAR)'A'));
  }
  return value;
}

static u8 player_has_extension(const TCHAR *path, const char *extension)
{
  u32 path_length = 0U;
  u32 extension_length = 0U;
  u32 i;

  if(path == NULL || extension == NULL)
  {
    return 0U;
  }

  while(path[path_length] != '\0' && path_length < PLAYER_PATH_SIZE)
  {
    path_length++;
  }
  while(extension[extension_length] != '\0')
  {
    extension_length++;
  }

  if(path_length >= PLAYER_PATH_SIZE || path_length < extension_length)
  {
    return 0U;
  }

  for(i = 0U; i < extension_length; i++)
  {
    if(player_ascii_lower(path[path_length - extension_length + i]) !=
       player_ascii_lower((TCHAR)extension[i]))
    {
      return 0U;
    }
  }

  return 1U;
}

static void player_free_stack(void)
{
  if(s_player_task_attr.stack_mem != NULL)
  {
    sys_thread_stack_free(s_player_task_attr.stack_mem);
    s_player_task_attr.stack_mem = NULL;
  }
}

static void player_close_codec(void)
{
  if(s_player_codec.close != NULL && s_player_codec.context != NULL)
  {
    s_player_codec.close(s_player_codec.context);
  }
  memset(&s_player_codec, 0, sizeof(s_player_codec));
}

static void player_close_file(void)
{
  if(s_player_file_opened != 0U)
  {
    f_close(&s_player_file);
    s_player_file_opened = 0U;
  }
}

static int player_open_codec(const TCHAR *path, Player_Info_t *info)
{
  if(player_has_extension(path, ".wav") != 0U)
  {
    return Player_WAV_Open(&s_player_file, &s_player_codec, info);
  }
  if(player_has_extension(path, ".mp3") != 0U)
  {
    return Player_MP3_Open(&s_player_file, &s_player_codec, info);
  }
  return PLAYER_CODEC_UNSUPPORTED;
}

/* All file I/O and decoding stay in WaveDataTransmitTask. */
static int player_prefetch(void)
{
  while(!s_feed.eof && s_feed.head - s_feed.tail < PLAYER_QUEUE_DEPTH)
  {
    u32 slot = s_feed.head % PLAYER_QUEUE_DEPTH;
    Player_Frame_t *frame = &s_feed.frames[slot];
    const u8 *pcm = NULL;
    u32 bytes = 0U;
    u32 start;
    int result;

    if(s_player_state == PLAYER_STATE_PLAYING &&
       (osThreadFlagsGet() & (EVENT_STOP_PLAYER | EVENT_SEEK_PLAYER | EVENT_PAUSE_PLAYER)) != 0U)
    {
      break;
    }
    __DMB();
    start = osKernelGetTickCount();
    result = s_player_codec.read_pcm(s_player_codec.context, &pcm, &bytes);
    s_player_codec_read_count++;
    player_update_max(&s_player_codec_read_max_ticks, osKernelGetTickCount() - start);
    if(result < 0 || bytes > s_player_codec.package_size || (bytes && !pcm))
    {
      PLAYER_AUDIO_LOG("TASK_ERROR:CODEC_READ:%d\r\n", result);
      return -1;
    }
    if(bytes != 0U)
    {
      memcpy(s_feed.data + slot * s_player_codec.package_size, pcm, bytes);
    }
    frame->bytes = bytes;
    frame->position = player_codec_position();
    frame->last = (result == PLAYER_CODEC_READ_EOF);
    s_feed.eof = frame->last;
    __DMB();
    s_feed.head++;
  }
  return 0;
}

/* Called by the owner during priming, then exclusively by MusicFeed. */
static int player_output_frame(u8 index, u8 running)
{
  u32 available = s_feed.head - s_feed.tail;
  u32 slot = s_feed.tail % PLAYER_QUEUE_DEPTH;
  Player_Frame_t *frame = &s_feed.frames[slot];
  u8 *pcm = s_feed.data + slot * s_player_codec.package_size;
  u32 start;
  int result;
  int size;

  __DMB();
  size = available ? (int)frame->bytes : 0;
  start = osKernelGetTickCount();
  result = running ? audio_card_try_refill(index, pcm, size) :
                     audio_card_write_to_buffer(index, pcm, size);
  player_update_max(&s_player_write_max_ticks, osKernelGetTickCount() - start);
  if(result < 0)
  {
    return -1;
  }
  if(result > 0)
  {
    s_feed_skipped++;
    return 0;
  }
  if(s_feed.drain != 0U)
  {
    return (--s_feed.drain == 0U) ? 1 : 0;
  }
  if(available == 0U)
  {
    s_feed_empty++;
    return 0;
  }
  if(!s_player_seek_pending)
  {
    s_player_position_seconds = frame->position;
  }
  if(frame->last)
  {
    s_feed.drain = 2U;
  }
  else if(running && !s_feed.eof && available - 1U < s_feed_low)
  {
    s_feed_low = available - 1U;
  }
  __DMB();
  s_feed.tail++;
  return 0;
}

static int player_prime_audio(void)
{
  s_feed.head = 0U;
  s_feed.tail = 0U;
  s_feed.eof = 0U;
  s_feed.drain = 0U;
  s_feed.sequence = 0U;
  s_feed.serviced = 0U;
  s_feed.result = 0;
  if(player_prefetch() < 0 || player_output_frame(0U, 0U) < 0 ||
     player_output_frame(1U, 0U) < 0)
  {
    return -1;
  }
  return player_prefetch();
}

static void audio_feeder(u8 index, u32 sequence)
{
  s_feed.sequence = sequence;
  (void)osThreadFlagsSet(s_feed_task, index == 0U ? EVENT_HALF_DMA : EVENT_OVER_DMA);
}

static void player_feed_task(void *argument)
{
  (void)argument;
  for(;;)
  {
    u32 flags = osThreadFlagsWait(EVENT_DMA_EMPTY, osFlagsWaitAny, osWaitForever);
    u32 sequence = s_feed.sequence;
    u8 index = audio_card_get_idle_buffer_index();

    if(sequence == s_feed.serviced || s_feed.result != 0)
    {
      continue;
    }
    if((flags & EVENT_DMA_EMPTY) == EVENT_DMA_EMPTY)
    {
      s_player_dma_both_event_count++;
    }
    s_feed_missed += sequence - s_feed.serviced - 1U;
    s_feed.serviced = sequence;
    /* If another IRQ changed the index, the new notification is pending. */
    if(sequence != s_feed.sequence)
    {
      s_feed_skipped++;
      continue;
    }
    s_feed.result = player_output_frame(index, 1U);
    (void)osThreadFlagsSet(s_player_task_handle, EVENT_FEED_UPDATE);
  }
}

static void player_free_feed(void)
{
  audio_card_register_tx_index(NULL);
  if(s_feed_task != NULL)
  {
    /* Higher priority, no blocking operations except its flag wait. */
    (void)osThreadTerminate(s_feed_task);
    s_feed_task = NULL;
  }
  if(s_feed_attr.stack_mem != NULL)
  {
    sys_thread_stack_free(s_feed_attr.stack_mem);
    s_feed_attr.stack_mem = NULL;
  }
  if(s_feed.data != NULL)
  {
    sys_free(SRAMEX, s_feed.data);
    s_feed.data = NULL;
  }
}

static int player_create_feed(void)
{
  s_feed.data = sys_malloc(SRAMEX, PLAYER_QUEUE_DEPTH * s_player_codec.package_size);
  s_feed_attr.stack_mem = sys_thread_stack_alloc(s_feed_attr.stack_size);
  if(s_feed.data == NULL || s_feed_attr.stack_mem == NULL)
  {
    return -1;
  }
  s_feed_task = osThreadNew(player_feed_task, NULL, &s_feed_attr);
  if(s_feed_task == NULL)
  {
    return -1;
  }
  audio_card_register_tx_index(audio_feeder);
  return 0;
}

static int player_seek_and_prime(u8 keep_paused)
{
  u16 position;
  u32 request_id;

  if(s_player_codec.seek == NULL ||
     s_player_codec.context == NULL || s_player_info.sample_rate == 0U ||
     s_player_codec.package_size == 0U)
  {
    return -1;
  }

  __DMB();
  position = s_player_seek_position;
  request_id = s_player_seek_request_id;
  __DMB();

  /* A request can update the shared target just after osThreadFlagsWait()
   * consumed an older seek flag.  The newer flag then remains pending even
   * though this invocation already picked up and completed that request.
   * Do not restart the decoder and I2S a second time for the same ID. */
  if(request_id != 0U && request_id == s_player_seek_processed_id)
  {
    player_complete_seek(request_id);
    return 0;
  }
  if(position > 1000U)
  {
    position = 1000U;
  }

  s_player_state = PLAYER_STATE_STARTING;
  audio_card_register_tx_index(NULL);
  audio_card_close();
  if(s_player_codec.seek(s_player_codec.context, position) != PLAYER_CODEC_READ_OK)
  {
    return -1;
  }
  player_set_position_from_permille(position);

  if(audio_card_open_prepare((int)s_player_info.sample_rate,
                             (int)s_player_info.bits_per_sample,
                             (int)s_player_info.channels,
                             (int)s_player_codec.package_size) != 0)
  {
    return -1;
  }
  audio_card_register_tx_index(audio_feeder);
  if(player_prime_audio() != 0)
  {
    return -1;
  }

  if(keep_paused == 0U)
  {
    if(audio_card_start() != 0)
    {
      return -1;
    }
    s_player_state = PLAYER_STATE_PLAYING;
  }
  else
  {
    s_player_state = PLAYER_STATE_PAUSED;
  }

  s_player_seek_processed_id = request_id;
  __DMB();
  player_complete_seek(request_id);
  return 0;
}

static void player_exit(Player_State_t final_state)
{
  osThreadId_t tid = s_player_task_handle;

  s_player_state = final_state;
  s_player_seek_pending = 0U;
  s_player_seekable = 0U;
  __DMB();
  player_free_feed();
  audio_card_close();
  player_close_codec();
  player_close_file();

  if(tid != NULL)
  {
    SysUnregisterThread(tid);
  }

  s_player_task_stack_space = osThreadGetStackSpace(tid);
  __DMB();
  s_player_task_exit_tick = osKernelGetTickCount();
  __DMB();
  osThreadExit();
}

static void player_pause_wait(void)
{
  u32 flags;
  u8 restart_on_resume = 0U;

  if(audio_card_pause() != 0)
  {
    PLAYER_AUDIO_LOG("TASK_ERROR:AUDIO_PAUSE\r\n");
    player_exit(PLAYER_STATE_ERROR);
  }

  s_player_state = PLAYER_STATE_PAUSED;
  while(1)
  {
    flags = osThreadFlagsWait(EVENT_PAUSE_WAIT,
                              osFlagsWaitAny,
                              osWaitForever);
    if((flags & osFlagsError) != 0U)
    {
      PLAYER_AUDIO_LOG("PauseWaitError\r\n");
      player_exit(PLAYER_STATE_ERROR);
    }
    if((flags & EVENT_STOP_PLAYER) != 0U)
    {
      player_exit(PLAYER_STATE_IDLE);
    }
    if((flags & EVENT_SEEK_PLAYER) != 0U)
    {
      if(player_seek_and_prime(1U) != 0)
      {
        PLAYER_AUDIO_LOG("TASK_ERROR:PLAYER_SEEK\r\n");
        player_exit(PLAYER_STATE_ERROR);
      }
      restart_on_resume = 1U;
    }
    if((flags & EVENT_RESUME_PLAYER) != 0U)
    {
      if(restart_on_resume != 0U)
      {
        if(audio_card_start() != 0)
        {
          PLAYER_AUDIO_LOG("TASK_ERROR:AUDIO_RESTART\r\n");
          player_exit(PLAYER_STATE_ERROR);
        }
        restart_on_resume = 0U;
      }
      else if(audio_card_resume() != 0)
      {
        PLAYER_AUDIO_LOG("TASK_ERROR:AUDIO_RESUME\r\n");
        player_exit(PLAYER_STATE_ERROR);
      }
      s_player_state = PLAYER_STATE_PLAYING;
      return;
    }
  }
}

void WavePlayTaskStop(osThreadId_t tid)
{
  if(tid == NULL || tid != s_player_task_handle)
  {
    return;
  }

  s_player_task_handle = NULL;
  s_player_task_exit_tick = 0U;
  s_player_task_stack_space = 0U;
  s_player_state = PLAYER_STATE_IDLE;
  s_player_seek_pending = 0U;
  s_player_seekable = 0U;
  __DMB();
  player_free_feed();
  audio_card_close();
  SysUnregisterThread(tid);
  (void)osThreadTerminate(tid);
  player_close_codec();
  player_close_file();
  player_free_stack();
}

int PlayerStart(const TCHAR *audio_path)
{
  Player_Info_t info;
  FRESULT file_result;
  int codec_result;

  PlayerCleanup();
  if(audio_path == NULL)
  {
    PLAYER_AUDIO_LOG("PlayerStart:NULL_PATH\r\n");
    return OPERATE_FAILED;
  }
  if(s_player_task_handle != NULL)
  {
    PLAYER_AUDIO_LOG("PlayerStart:BUSY\r\n");
    return OPERATE_FAILED;
  }
  if(player_copy_path(s_player_path, PLAYER_PATH_SIZE, audio_path) == 0U)
  {
    PLAYER_AUDIO_LOG("PlayerStart:PATH_TOO_LONG\r\n");
    return OPERATE_FAILED;
  }

  player_close_codec();
  player_close_file();
  memset(&info, 0, sizeof(info));
  memset(&s_player_info, 0, sizeof(s_player_info));
  s_player_position_seconds = 0U;
  s_player_seek_position = 0U;
  s_player_seek_request_id = 0U;
  s_player_seek_processed_id = 0U;
  s_player_seek_pending = 0U;
  s_player_seekable = 0U;
  s_player_task_stack_space = 0U;
  s_player_task_exit_tick = 0U;
  s_player_state = PLAYER_STATE_STARTING;

  file_result = f_open(&s_player_file, audio_path, FA_READ);
  if(file_result != FR_OK)
  {
    PLAYER_AUDIO_LOG("PlayerStart:f_open:%d\r\n", file_result);
    s_player_state = PLAYER_STATE_ERROR;
    return OPERATE_FAILED;
  }
  s_player_file_opened = 1U;

  player_reset_audio_stats();
  codec_result = player_open_codec(audio_path, &info);
  if(codec_result != PLAYER_CODEC_READ_OK)
  {
    PLAYER_AUDIO_LOG("PlayerStart:codec:%d\r\n", codec_result);
    player_close_codec();
    player_close_file();
    s_player_state = PLAYER_STATE_ERROR;
    return OPERATE_FAILED;
  }

  audio_card_init(audio_card_get_volume());
  if(audio_card_open_prepare((int)info.sample_rate,
                             (int)info.bits_per_sample,
                             (int)info.channels,
                             (int)s_player_codec.package_size) != 0)
  {
    PLAYER_AUDIO_LOG("PlayerStart:AUDIO_UNSUPPORTED\r\n");
    player_close_codec();
    player_close_file();
    s_player_state = PLAYER_STATE_ERROR;
    return OPERATE_FAILED;
  }

  if(s_player_task_attr.stack_mem == NULL)
  {
    s_player_task_attr.stack_mem = sys_thread_stack_alloc((u32)s_player_task_attr.stack_size);
  }
  if(s_player_task_attr.stack_mem == NULL || player_create_feed() != 0)
  {
    player_free_feed();
    player_free_stack();
    audio_card_close();
    player_close_codec();
    player_close_file();
    s_player_state = PLAYER_STATE_ERROR;
    return OPERATE_FAILED;
  }

  s_player_info = info;
  s_player_seekable = (s_player_codec.seek != NULL &&
                       info.duration_seconds != 0U) ? 1U : 0U;
  s_player_task_handle = SysCreateThread(WaveDataTransmitTask,
                                         &s_player_file,
                                         &s_player_task_attr,
                                         0U);
  if(s_player_task_handle == NULL)
  {
    player_free_feed();
    audio_card_close();
    player_close_codec();
    player_close_file();
    player_free_stack();
    memset(&s_player_info, 0, sizeof(s_player_info));
    s_player_seekable = 0U;
    s_player_state = PLAYER_STATE_ERROR;
    return OPERATE_FAILED;
  }

  PLAYER_AUDIO_LOG("Player codec=%d sample=%lu channels=%u bits=%u bitrate=%lu\r\n",
                    (int)info.codec,
                    (unsigned long)info.sample_rate,
                    (unsigned int)info.channels,
                    (unsigned int)info.bits_per_sample,
                    (unsigned long)info.bitrate);
  return SYSTEM_STATUS_OK;
}

void PlayerCleanup(void)
{
  u32 now;

  if(s_player_task_handle == NULL || s_player_task_exit_tick == 0U)
  {
    return;
  }

  now = osKernelGetTickCount();
  if((now - s_player_task_exit_tick) < PLAYER_CLEANUP_DELAY_TICKS)
  {
    return;
  }

  player_free_stack();
  s_player_task_handle = NULL;
  s_player_task_exit_tick = 0U;
}

int PlayerPause(void)
{
  u32 flags;

  PlayerCleanup();
  if(s_player_task_handle == NULL || s_player_task_exit_tick != 0U)
  {
    return OPERATE_FAILED;
  }
  if(s_player_state == PLAYER_STATE_PAUSED)
  {
    return SYSTEM_STATUS_OK;
  }

  flags = osThreadFlagsSet(s_player_task_handle, EVENT_PAUSE_PLAYER);
  return ((flags & osFlagsError) != 0U) ? OPERATE_FAILED : SYSTEM_STATUS_OK;
}

int PlayerResume(void)
{
  u32 flags;

  PlayerCleanup();
  if(s_player_task_handle == NULL || s_player_task_exit_tick != 0U)
  {
    return OPERATE_FAILED;
  }
  if(s_player_state != PLAYER_STATE_PAUSED)
  {
    return SYSTEM_STATUS_OK;
  }

  flags = osThreadFlagsSet(s_player_task_handle, EVENT_RESUME_PLAYER);
  return ((flags & osFlagsError) != 0U) ? OPERATE_FAILED : SYSTEM_STATUS_OK;
}

int PlayerTogglePause(void)
{
  return (s_player_state == PLAYER_STATE_PAUSED) ? PlayerResume() : PlayerPause();
}

int PlayerStop(void)
{
  u32 flags;

  PlayerCleanup();
  if(s_player_task_handle == NULL || s_player_task_exit_tick != 0U)
  {
    s_player_state = PLAYER_STATE_IDLE;
    s_player_seek_pending = 0U;
    __DMB();
    return SYSTEM_STATUS_OK;
  }

  s_player_state = PLAYER_STATE_STOPPING;
  s_player_seek_pending = 0U;
  __DMB();
  flags = osThreadFlagsSet(s_player_task_handle, EVENT_STOP_PLAYER);
  return ((flags & osFlagsError) != 0U) ? OPERATE_FAILED : SYSTEM_STATUS_OK;
}

u8 PlayerIsBusy(void)
{
  PlayerCleanup();
  return (s_player_task_handle != NULL) ? 1U : 0U;
}

Player_State_t PlayerGetState(void)
{
  return s_player_state;
}

int PlayerGetInfo(Player_Info_t *info)
{
  if(info == NULL)
  {
    return OPERATE_FAILED;
  }

  *info = s_player_info;
  return SYSTEM_STATUS_OK;
}

u32 PlayerGetPositionSeconds(void)
{
  u32 position;

  __DMB();
  position = s_player_position_seconds;
  __DMB();
  return position;
}

u8 PlayerCanSeek(void)
{
  __DMB();
  return (s_player_seekable != 0U &&
          s_player_task_handle != NULL &&
          s_player_task_exit_tick == 0U) ? 1U : 0U;
}

u8 PlayerSeekIsPending(void)
{
  __DMB();
  return s_player_seek_pending;
}

u16 PlayerGetSeekTargetPermille(void)
{
  u16 position;

  __DMB();
  position = s_player_seek_position;
  __DMB();
  return position;
}

int PlayerSeekPermille(u16 position)
{
  u32 flags;
  u32 request_id;

  PlayerCleanup();
  if(s_player_task_handle == NULL || s_player_task_exit_tick != 0U ||
     s_player_seekable == 0U)
  {
    return OPERATE_FAILED;
  }

  if(position > 1000U)
  {
    position = 1000U;
  }

  request_id = s_player_seek_request_id + 1U;
  if(request_id == 0U)
  {
    request_id = 1U;
  }
  s_player_seek_position = position;
  s_player_seek_request_id = request_id;
  s_player_seek_pending = 1U;
  player_set_position_from_permille(position);
  __DMB();
  flags = osThreadFlagsSet(s_player_task_handle, EVENT_SEEK_PLAYER);
  if((flags & osFlagsError) != 0U)
  {
    player_complete_seek(request_id);
    return OPERATE_FAILED;
  }

  return SYSTEM_STATUS_OK;
}

const TCHAR *PlayerGetCurrentPath(void)
{
  return s_player_path;
}

static void WaveDataTransmitTask(void *argument)
{
  u32 flags;
  int fill_result;

  (void)argument;
  s_player_task_handle = osThreadGetId();
  __DMB();

  if(player_prime_audio() != 0)
  {
    player_exit(PLAYER_STATE_ERROR);
  }

  if(audio_card_start() != 0)
  {
    PLAYER_AUDIO_LOG("TASK_ERROR:AUDIO_START\r\n");
    player_exit(PLAYER_STATE_ERROR);
  }
  s_player_state = PLAYER_STATE_PLAYING;

  while(1)
  {
    flags = osThreadFlagsWait(EVENT_PLAYER_WAIT, osFlagsWaitAny, 20000U);
    if((flags & osFlagsError) != 0U)
    {
      PLAYER_AUDIO_LOG("WaitEventError\r\n");
      player_exit(PLAYER_STATE_ERROR);
    }
    if((flags & EVENT_STOP_PLAYER) != 0U)
    {
      player_exit(PLAYER_STATE_IDLE);
    }
    if((flags & EVENT_SEEK_PLAYER) != 0U)
    {
      if(player_seek_and_prime(0U) != 0)
      {
        PLAYER_AUDIO_LOG("TASK_ERROR:PLAYER_SEEK\r\n");
        player_exit(PLAYER_STATE_ERROR);
      }
    }

    fill_result = s_feed.result;
    if(fill_result == 0 && (flags & EVENT_PAUSE_PLAYER) != 0U)
    {
      player_pause_wait();
    }
    if(fill_result == 0)
    {
      fill_result = player_prefetch();
    }
    if(fill_result != 0)
    {
      if(fill_result > 0)
      {
        PLAYER_AUDIO_LOG("PlayOver\r\n");
      }
      player_exit((fill_result > 0) ? PLAYER_STATE_IDLE : PLAYER_STATE_ERROR);
    }
  }
}

int player_audio_stats_cmd(int argc, char *argv[])
{
  audio_card_stats_t stats;
  Player_MP3_Stats_t mp3_stats;
  u32 stack_space;

  if(argc > 1 && argv[1] != NULL && argv[1][0] == 'r')
  {
    player_reset_audio_stats();
    shellPrintEndLine(&shell, "Audio stats reset\r\n");
    return 0;
  }

  audio_card_get_stats(&stats);
  Player_MP3_GetStats(&mp3_stats);
  stack_space = s_player_task_stack_space;
  if(s_player_task_handle != NULL && s_player_task_exit_tick == 0U)
  {
    stack_space = osThreadGetStackSpace(s_player_task_handle);
  }
  shellPrintEndLine(&shell, "Audio stats:\r\n");
  shellPrintEndLine(&shell, "  freq=%lu pkg=%lu pcm=%lu\r\n",
                    (unsigned long)audio_card_get_freq(),
                    (unsigned long)audio_card_get_pkg_size(),
                    (unsigned long)audio_card_get_pcm_size());
  shellPrintEndLine(&shell, "  dma half=%lu full=%lu both=%lu late=%lu\r\n",
                    (unsigned long)stats.half_count,
                    (unsigned long)stats.full_count,
                    (unsigned long)s_player_dma_both_event_count,
                    (unsigned long)stats.late_write_count);
  shellPrintEndLine(&shell, "  codec count=%lu max_tick=%lu write_max_tick=%lu\r\n",
                    (unsigned long)s_player_codec_read_count,
                    (unsigned long)s_player_codec_read_max_ticks,
                    (unsigned long)s_player_write_max_ticks);
  shellPrintEndLine(&shell, "  queue low=%lu empty=%lu missed=%lu skipped=%lu\r\n",
                    (unsigned long)s_feed_low, (unsigned long)s_feed_empty,
                    (unsigned long)s_feed_missed, (unsigned long)s_feed_skipped);
  shellPrintEndLine(&shell, "  mp3 reads=%lu read_max_tick=%lu offset=%lu decode_max_tick=%lu\r\n",
                    (unsigned long)mp3_stats.read_count,
                    (unsigned long)mp3_stats.read_max_ticks,
                    (unsigned long)mp3_stats.read_max_offset,
                    (unsigned long)mp3_stats.decode_max_ticks);
  shellPrintEndLine(&shell, "  udr=%lu dma_err=%lu i2s_err=%lu last_err=0x%08lX last_sr=0x%08lX\r\n",
                    (unsigned long)stats.udr_count,
                    (unsigned long)stats.dma_error_count,
                    (unsigned long)stats.i2s_error_count,
                    (unsigned long)stats.last_error,
                    (unsigned long)stats.last_sr);
  shellPrintEndLine(&shell, "  task_stack_free=%lu\r\n",
                    (unsigned long)stack_space);
  shellPrintEndLine(&shell, "  mp3 sync=%lu decode=%lu main=%lu format=%lu recover=%lu conceal=%lu last=%ld\r\n",
                    (unsigned long)mp3_stats.sync_miss_count,
                    (unsigned long)mp3_stats.decode_error_count,
                    (unsigned long)mp3_stats.main_data_underflow_count,
                    (unsigned long)mp3_stats.format_mismatch_count,
                    (unsigned long)mp3_stats.recovery_count,
                    (unsigned long)mp3_stats.concealed_frame_count,
                    (long)mp3_stats.last_decode_error);
  shellPrintEndLine(&shell, "  mp3 bad rate=%lu channels=%u samples=%lu\r\n",
                    (unsigned long)mp3_stats.last_bad_sample_rate,
                    (unsigned int)mp3_stats.last_bad_channels,
                    (unsigned long)mp3_stats.last_bad_output_samps);
  shellPrintEndLine(&shell, "  mem ccm=%u/1000 ex=%u/1000\r\n",
                    (unsigned int)sys_mem_perused(SRAMCCM),
                    (unsigned int)sys_mem_perused(SRAMEX));
  return 0;
}

SHELL_EXPORT_CMD(
SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN),
audiostat, player_audio_stats_cmd, audio playback diagnostic stats);

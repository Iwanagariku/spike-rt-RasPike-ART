#include "kernel_cfg.h"
#include "app.h"
#include <stdio.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <serial/newlib.h>

#include <spike/pup/motor.h>
#include <spike/pup/forcesensor.h>
#include <spike/pup/ultrasonicsensor.h>
#include <spike/hub/display.h>

/*
 * 超音波センサの視野(FOV)調査プログラム。
 *
 * 正面に物体を固定で置いた状態で実行すると、+SWEEP_HALF_RANGE_DEGと
 * -SWEEP_HALF_RANGE_DEGの間をその場で往復旋回しながら
 * 「モータのエンコーダ角度(motor_deg), 距離(distance_mm), 物体を検出しているか(detected)」
 * をUSBシリアルにCSV出力する。あとでmotor_degとdetectedの関係を見れば、
 * どの角度範囲で物体を検出できていたか(=視野の広さ)が分かる。
 *
 * 旋回は片方向に回り続けるのではなく、+側の目標角度に達したら反転して-側の
 * 目標角度まで、そこでまた反転して+側まで…という往復動作にしている
 * (センサーやモータへの配線が同じ向きに回り続けて絡まるのを防ぐため)。
 *
 * detectedはdistanceが有効範囲内(0〜1999mm)かどうかで判定する。
 * pup_ultrasonic_sensor_presence()は「他の超音波センサーが発する音を検出しているか」を
 * 調べる別モードで、固定した物体自体は超音波を発しないため常にfalseになる
 * (実機検証で確認済み)。物体検出にはdistanceベースの判定を使うこと。
 *
 * IMUは使わない(キャリブレーション待ちでハングする問題を避けるため)。
 * 角度の基準にはモータのエンコーダ値を使う(ドリフトせず正確。ただし
 * ロボット本体の回転角度そのものではなく、車輪ギア比に応じた相対値である点に注意)。
 *
 * ログ出力はmain_taskから直接fprintfせず、log_task(専用タスク)に分離している。
 * USBシリアルはPC側がポートを開いて読み取るまで送信バッファが詰まってブロックする
 * 実装になっており、PC未接続のままmain_taskで直接fprintfすると起動直後に
 * フリーズしてフォースセンサーにも反応しなくなる(実機検証で確認済みの不具合)。
 * ここではmain_taskはログ文字列をリングバッファに積むだけ(満杯なら捨てる、
 * 常に即座に返る)にし、実際のブロッキングしうる書き込みはlog_task側に
 * 閉じ込めることで、PCの接続有無に関わらずmain_taskの旋回・センサ計測は
 * 止まらないようにしている。
 */

/* ポート定義(実機の接続に合わせて変更すること) */
static const pbio_port_id_t left_motor_port        = PBIO_PORT_ID_B;
static const pbio_port_id_t right_motor_port       = PBIO_PORT_ID_A;
static const pbio_port_id_t force_sensor_port      = PBIO_PORT_ID_D;
static const pbio_port_id_t ultrasonic_sensor_port = PBIO_PORT_ID_F;

/* その場旋回のパワー(左右逆符号で回転する)。視野境界を細かく見たいのでゆっくりめだが、
   低すぎると静止摩擦に負けて実際には回らないことがあるので少し引き上げてある */
#define SPIN_POWER          (35)

/* 往復旋回の片側の目標角度[エンコーダ度(motor_deg)]。ここに達したら逆方向へ反転する。
   motor_degは車輪ギア比に応じた相対値でロボット本体の実回転角度とは一致しないため、
   実機のロボットを手で実際に180°回してmotor_degの値を確認し、その値に合わせて
   この定数を調整すること(単純にエンコーダ度=本体角度とは限らない)。 */
#define SWEEP_HALF_RANGE_DEG (180)

/* 旋回を続ける時間[msec](安全のための上限。エンコーダに関係なくここで必ず止まる) */
#define SCAN_DURATION_MS    (8000)

/* サンプリング周期[msec] */
#define SAMPLE_INTERVAL_MS  (30)

/* USBシリアルへのCSV出力は毎サンプルではなく、この回数に1回だけ行う(負荷軽減用の間引き) */
#define SERIAL_LOG_DIVIDER  (2)

/*
 * ログ用リングバッファ(main_task -> log_task の1対1受け渡し)。
 * head はmain_task(生産者)だけが、tail はlog_task(消費者)だけが更新するので、
 * 単純なvolatileなインデックス管理だけでロック無しに安全に使える。
 */
#define LOG_QUEUE_SIZE   64
#define LOG_LINE_MAXLEN  80

typedef struct {
  char text[LOG_LINE_MAXLEN];
} log_line_t;

static log_line_t          log_queue[LOG_QUEUE_SIZE];
static volatile uint32_t   log_head = 0;
static volatile uint32_t   log_tail = 0;

/* ログを1行キューに積む。バッファが満杯の場合は何もせず即座に返る(行を諦める)。
   USBシリアルの実際の送信(ブロックしうる)はここでは行わない。 */
static void log_printf(const char *fmt, ...) {
  uint32_t next = (log_head + 1) % LOG_QUEUE_SIZE;
  if (next == log_tail) {
    /* キュー満杯: 診断ログなので欠落を許容し、ここで諦める */
    return;
  }

  va_list ap;
  va_start(ap, fmt);
  vsnprintf(log_queue[log_head].text, LOG_LINE_MAXLEN, fmt, ap);
  va_end(ap);

  log_head = next;
}

/* ログ出力専用タスク。キューに積まれた行をUSBシリアルへ書き出す。
   PC未接続でここがブロックしてもmain_taskには一切影響しない。 */
void log_task(intptr_t unused) {
  FILE *fp = serial_open_newlib_file(SIO_USB_PORTID);

  for (;;) {
    if (log_tail != log_head) {
      fputs(log_queue[log_tail].text, fp);
      log_tail = (log_tail + 1) % LOG_QUEUE_SIZE;
    } else {
      dly_tsk(5 * 1000);
    }
  }
}

/* メインタスク(起動時にのみ関数コールされる) */
void main_task(intptr_t unused) {
  log_printf("+-------------------------------------------+\n");
  log_printf("|   Ultrasonic Sensor Field-of-View Survey   |\n");
  log_printf("+-------------------------------------------+\n");
  log_printf("Place a fixed object in front of the sensor before starting.\n");

  /* デバイスの取得 */
  pup_motor_t  *left_motor        = pup_motor_get_device(left_motor_port);
  pup_motor_t  *right_motor       = pup_motor_get_device(right_motor_port);
  pup_device_t *force_sensor      = pup_force_sensor_get_device(force_sensor_port);
  pup_device_t *ultrasonic_sensor = pup_ultrasonic_sensor_get_device(ultrasonic_sensor_port);

  /* ポート不一致等でデバイスが見つからない場合、NULLのまま使うとクラッシュするのでここで止める */
  if (left_motor == NULL || right_motor == NULL || force_sensor == NULL || ultrasonic_sensor == NULL) {
    log_printf("ERROR: device not found. left_motor(port %c)=%p right_motor(port %c)=%p force_sensor(port %c)=%p ultrasonic_sensor(port %c)=%p\n",
            left_motor_port,  (void*)left_motor,
            right_motor_port, (void*)right_motor,
            force_sensor_port, (void*)force_sensor,
            ultrasonic_sensor_port, (void*)ultrasonic_sensor);
    log_printf("Check the port wiring and fix left_motor_port/right_motor_port/force_sensor_port/ultrasonic_sensor_port in app.c.\n");
    while (1) {
      dly_tsk(1000 * 1000);
    }
  }

  /* モータの初期化(2輪とも正のパワーで前進する向きに揃え、エンコーダを0にリセット)。
     起動直後すぐに呼ぶとPBIO_ERROR_AGAINが返ることがあるため、成功するまでリトライする。
     これを無視するとモータが正しく初期化されないまま(内部的にはコマンドを受け付けない状態のまま)
     set_powerを呼んでも実際には回らない、ということが起こりうる。 */
  {
    pbio_error_t err;
    int retry;

    for (retry = 0; retry < 20; retry++) {
      err = pup_motor_setup(left_motor, PUP_DIRECTION_COUNTERCLOCKWISE, true);
      if (err != PBIO_ERROR_AGAIN) {
        break;
      }
      dly_tsk(100 * 1000);
    }
    if (err != PBIO_SUCCESS) {
      log_printf("ERROR: left motor setup failed: %s\n", pbio_error_str(err));
    }

    for (retry = 0; retry < 20; retry++) {
      err = pup_motor_setup(right_motor, PUP_DIRECTION_CLOCKWISE, true);
      if (err != PBIO_ERROR_AGAIN) {
        break;
      }
      dly_tsk(100 * 1000);
    }
    if (err != PBIO_SUCCESS) {
      log_printf("ERROR: right motor setup failed: %s\n", pbio_error_str(err));
    }
  }

  hub_display_off();

  /* フォースセンサーが押下されるまで待機 */
  log_printf("Press force sensor to start scanning...\n");
  while (!pup_force_sensor_touched(force_sensor)) {
    dly_tsk(10 * 1000);
  }

  /* 念のためエンコーダを0にリセットしてから開始 */
  pup_motor_reset_count(left_motor);

  log_printf("SCAN_START\n");
  log_printf("motor_deg,distance_mm,detected\n");

  /* その場で旋回開始(左右のモータに逆向きのパワーを与える)。
     directionが+1なら+側へ、-1なら-側へ回る。往復動作は下のループ内で
     motor_degがSWEEP_HALF_RANGE_DEGに達するたびにdirectionを反転させて実現する。 */
  int direction = 1;
  {
    pbio_error_t err;
    err = pup_motor_set_power(left_motor, direction * SPIN_POWER);
    if (err != PBIO_SUCCESS) {
      log_printf("ERROR: left motor set_power failed: %s\n", pbio_error_str(err));
    }
    err = pup_motor_set_power(right_motor, -direction * SPIN_POWER);
    if (err != PBIO_SUCCESS) {
      log_printf("ERROR: right motor set_power failed: %s\n", pbio_error_str(err));
    }
  }

  /* SCAN_DURATION_MS経過するまで、+SWEEP_HALF_RANGE_DEGと-SWEEP_HALF_RANGE_DEGの
     間を往復しながらモータ角度・距離・検出有無を記録し続ける */
  uint32_t elapsed_ms = 0;
  uint32_t sample_count = 0;
  while (elapsed_ms < SCAN_DURATION_MS) {
    int32_t motor_deg = pup_motor_get_count(left_motor);

    /* 目標角度に達したら回転方向を反転させる(配線が絡まないよう片方向に回り続けない) */
    if (direction > 0 && motor_deg >= SWEEP_HALF_RANGE_DEG) {
      direction = -1;
      pup_motor_set_power(left_motor, direction * SPIN_POWER);
      pup_motor_set_power(right_motor, -direction * SPIN_POWER);
    } else if (direction < 0 && motor_deg <= -SWEEP_HALF_RANGE_DEG) {
      direction = 1;
      pup_motor_set_power(left_motor, direction * SPIN_POWER);
      pup_motor_set_power(right_motor, -direction * SPIN_POWER);
    }

    int32_t distance   = pup_ultrasonic_sensor_distance(ultrasonic_sensor);
    /* distanceは失敗時/範囲外に負値(内部的には-pbio_error_tのエラー番号)を返す実装であり、
       公式Pybricksのdistance実装も「負または2000mm以上は無効(範囲外)」として扱っている。
       これに合わせて、有効範囲内かどうかを物体検出の判定に使う。
       (pup_ultrasonic_sensor_presence()は「他の超音波センサーが発する音を検出しているか」を
       調べる別モードであり、固定した物体自体は超音波を発しないので常にfalseになる。
       実機検証で確認済みのため、視野調査の検出判定には使わない。) */
    bool    detected   = (distance >= 0 && distance < 2000);

    /* CSV形式(モータ角度, 距離mm, 検出有無)でUSBシリアルに出力(PCでの後解析用)。負荷軽減のため間引く */
    if ((sample_count % SERIAL_LOG_DIVIDER) == 0) {
      log_printf("%ld,%ld,%d\n", (long)motor_deg, (long)distance, detected ? 1 : 0);
    }
    sample_count++;

    /* 視野に入っている(検出中)かどうかをハブディスプレイでリアルタイムに可視化する
       (全点灯=検出中、消灯=視野外) */
    if (detected) {
      static uint8_t full_on[5][5];
      for (int row = 0; row < 5; row++) {
        for (int col = 0; col < 5; col++) {
          full_on[row][col] = 100;
        }
      }
      hub_display_image((uint8_t*)full_on);
    } else {
      hub_display_off();
    }

    dly_tsk(SAMPLE_INTERVAL_MS * 1000);
    elapsed_ms += SAMPLE_INTERVAL_MS;
  }

  /* モータを停止 */
  pup_motor_stop(left_motor);
  pup_motor_stop(right_motor);

  log_printf("SCAN_END\n");
  log_printf("Scan complete. Check motor_deg range where detected=1 to find the FOV width.\n");

  hub_display_off();

  /* タスク終了(この行には到達しない) */
  ext_tsk();
}

#include "hold.h"
#include "main.h"

#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <string.h>

/* ============================================================
 * Tham so khoi dau de kiem tra logic.
 * CHUA duoc can chinh khi bay.
 * ============================================================ */

/* Vi tri -> van toc */
#define H_POS_P          0.30f

/* Van toc -> gia toc */
#define H_VEL_P          1.00f
#define H_VEL_I          0.05f

#define H_MAX_SPEED      1.00f   /* m/s */
#define H_REF_ACCEL      0.50f   /* m/s^2 */
#define H_MAX_ACCEL      1.00f   /* m/s^2 */
#define H_MAX_TILT_DEG   8.00f

#define H_I_LIMIT        0.30f   /* m/s^2 */
#define H_MAX_LEAD       2.00f   /* m */
#define H_DEADBAND       0.05f

/* Khop voi map(...,30) va map(...,50) trong main. */
#define H_MANUAL_ROLL    30.0f
#define H_MANUAL_PITCH   50.0f

/* Quy uoc goc cua bo dieu khien:
   Roll duong: nghien sang phai.
   Pitch duong: ngoc mui.

   Can doi chieu voi quy uoc IMU/PID tren board. */
#define H_ROLL_SIGN      1.0f
#define H_PITCH_SIGN     1.0f

#define H_NAV_MAX_MS     1000u
#define H_YAW_MAX_MS      100u
#define H_WARMUP_MS      3000u

/* Kalman GPS-only:
   Moi truc uoc luong [vi tri, van toc].

   R: phuong sai phep do vi tri, m^2.
   Q: mat do nhieu gia toc, m^2/s^3.

   Ban nay CHUA ket hop gia toc IMU. */
#define H_KAL_R          4.0f
#define H_KAL_Q          1.0f

#define H_G              9.80665f
#define H_RAD            0.017453292519943295f
#define H_DEG            57.29577951308232f


/* ============================================================
 * Bien noi bo
 * ============================================================ */

typedef struct
{
    float p;
    float v;

    float p00;
    float p01;
    float p11;
} Axis_t;

typedef struct
{
    double lat0;
    double lon0;

    float n;
    float e;
    float vn;
    float ve;

    uint32_t tick;
    uint8_t ready;
} Nav_t;

HoldStatus_t pos_hold;

static Nav_t nav_shared;

static Axis_t axis_n;
static Axis_t axis_e;

static double origin_lat;
static double origin_lon;

static uint8_t have_origin;
static uint8_t filter_started;

static uint32_t previous_tick;
static uint32_t good_since;

static float yaw_value;
static uint32_t yaw_tick;
static uint8_t yaw_ready;

static uint8_t acquired;

static float target_n;
static float target_e;

static float reference_vn;
static float reference_ve;

static float integral_n;
static float integral_e;


/* ============================================================
 * Ham phu
 * ============================================================ */

static float limit(float x, float lo, float hi)
{
    return fmaxf(lo, fminf(hi, x));
}

static float length(float n, float e)
{
    return sqrtf(n * n + e * e);
}

static void limit_vector(float *n, float *e, float maximum)
{
    float v = length(*n, *e);

    if (v > maximum)
    {
        *n *= maximum / v;
        *e *= maximum / v;
    }
}

static float stick(float x)
{
    x = limit(x, -1.0f, 1.0f);

    if (fabsf(x) <= H_DEADBAND)
        return 0.0f;

    return copysignf(
        (fabsf(x) - H_DEADBAND) / (1.0f - H_DEADBAND),
        x);
}

static void reset_control(void)
{
    acquired = 0u;

    reference_vn = 0.0f;
    reference_ve = 0.0f;

    integral_n = 0.0f;
    integral_e = 0.0f;
}

void Hold_Reset(void)
{
    memset(&pos_hold, 0, sizeof(pos_hold));
    memset(&nav_shared, 0, sizeof(nav_shared));

    have_origin = 0u;
    filter_started = 0u;
    yaw_ready = 0u;

    reset_control();
}

static void publish_nav(const Nav_t *n)
{
    taskENTER_CRITICAL();

    nav_shared = *n;

    taskEXIT_CRITICAL();
}


/* ============================================================
 * Chuyen LAT/LON sang Bac/Dong, don vi met
 * ============================================================ */

static uint8_t local_ne(double lat,
                        double lon,
                        float *n,
                        float *e)
{
    const double rad = 0.017453292519943295;
    const double radius = 6371000.0;

    if (!isfinite(lat) ||
        !isfinite(lon) ||
        fabs(lat) >= 85.0 ||
        fabs(lon) > 180.0)
    {
        return 0u;
    }

    double dl = lon - origin_lon;

    if (dl > 180.0)
        dl -= 360.0;
    else if (dl < -180.0)
        dl += 360.0;

    double north =
        (lat - origin_lat) * rad * radius;

    double east =
        dl * rad * radius * cos(origin_lat * rad);

    /* Gioi han pham vi cuc bo 5 km quanh moc. */
    if (north * north + east * east > 5000.0 * 5000.0)
        return 0u;

    *n = (float)north;
    *e = (float)east;

    return 1u;
}


/* ============================================================
 * Kalman vi tri/van toc
 * ============================================================ */

static void axis_reset(Axis_t *a, float position)
{
    *a = (Axis_t){
        .p = position,
        .v = 0.0f,

        .p00 = H_KAL_R,
        .p01 = 0.0f,
        .p11 = 9.0f
    };
}

static uint8_t axis_update(Axis_t *a,
                           float measurement,
                           float dt)
{
    /* Prediction: mo hinh van toc khong doi. */
    float p = a->p + a->v * dt;

    float aa =
        a->p00 +
        2.0f * dt * a->p01 +
        dt * dt * a->p11 +
        H_KAL_Q * dt * dt * dt / 3.0f;

    float b =
        a->p01 +
        dt * a->p11 +
        H_KAL_Q * dt * dt / 2.0f;

    float c =
        a->p11 + H_KAL_Q * dt;

    float variance = aa + H_KAL_R;
    float innovation = measurement - p;

    /* Loai buoc nhay lon bat thuong. */
    if (!isfinite(variance) ||
        variance <= 0.0f ||
        fabsf(innovation) >
            fmaxf(12.0f, 5.0f * sqrtf(variance)))
    {
        return 0u;
    }

    /* Correction bang vi tri GPS. */
    a->p = p + aa / variance * innovation;
    a->v += b / variance * innovation;

    a->p00 = H_KAL_R * aa / variance;
    a->p01 = H_KAL_R * b / variance;
    a->p11 = fmaxf(1.0e-6f, c - b * b / variance);

    return isfinite(a->p) &&
           isfinite(a->v) &&
           fabsf(a->v) < 20.0f;
}


/* ============================================================
 * Task cham: nhan phep do GPS
 * ============================================================ */

void Hold_UpdateGPS(double latitude,
                    double longitude,
                    uint32_t sample_tick,
                    uint8_t valid)
{
    uint32_t now = HAL_GetTick();

    /* Chi task nay ghi nav_shared.
       Hold_Reset() chi goi truoc scheduler. */
    Nav_t next = nav_shared;

    if (!valid ||
        (uint32_t)(now - sample_tick) > H_NAV_MAX_MS)
    {
        filter_started = 0u;
        next.ready = 0u;

        publish_nav(&next);
        return;
    }

    /* Chi cap nhat khi co phep do moi. */
    if (filter_started && sample_tick == previous_tick)
        return;

    /* Moc toa do duoc chot mot lan cho lan chay hien tai. */
    if (!have_origin)
    {
        if (!isfinite(latitude) ||
            !isfinite(longitude) ||
            fabs(latitude) >= 85.0 ||
            fabs(longitude) > 180.0)
        {
            return;
        }

        origin_lat = latitude;
        origin_lon = longitude;
        have_origin = 1u;
    }

    float n;
    float e;

    if (!local_ne(latitude, longitude, &n, &e))
    {
        filter_started = 0u;
        next.ready = 0u;

        publish_nav(&next);
        return;
    }

    uint32_t elapsed =
        (uint32_t)(sample_tick - previous_tick);

    if (!filter_started || elapsed > H_NAV_MAX_MS)
    {
        axis_reset(&axis_n, n);
        axis_reset(&axis_e, e);

        good_since = sample_tick;
        filter_started = 1u;
    }
    else
    {
        float sample_dt = elapsed * 0.001f;

        if (!axis_update(&axis_n, n, sample_dt) ||
            !axis_update(&axis_e, e, sample_dt))
        {
            filter_started = 0u;
            next.ready = 0u;

            publish_nav(&next);
            return;
        }
    }

    previous_tick = sample_tick;

    next = (Nav_t){
        .lat0 = origin_lat,
        .lon0 = origin_lon,

        .n = axis_n.p,
        .e = axis_e.p,

        .vn = axis_n.v,
        .ve = axis_e.v,

        .tick = sample_tick,

        .ready =
            (uint32_t)(sample_tick - good_since)
                >= H_WARMUP_MS
    };

    publish_nav(&next);
}


/* ============================================================
 * Nhan goc yaw tu bo uoc luong huong
 * ============================================================ */

void Hold_SetYaw(float yaw_deg,
                 uint8_t valid,
                 uint32_t tick_ms)
{
    taskENTER_CRITICAL();

    yaw_ready = valid && isfinite(yaw_deg);

    yaw_value =
        yaw_ready ? remainderf(yaw_deg, 360.0f) : 0.0f;

    yaw_tick = tick_ms;

    taskEXIT_CRITICAL();
}


/* ============================================================
 * Task nhanh: dieu khien giu vi tri
 * ============================================================ */

static void inactive(HoldMode_t mode)
{
    reset_control();

    pos_hold.active = 0u;
    pos_hold.mode = mode;
}

void Hold_Control(uint8_t enabled,
                  uint8_t armed,
                  float dt,
                  float *roll_deg,
                  float *pitch_deg)
{
    Nav_t nav;

    float yaw;
    uint8_t yaw_ok;

    uint32_t yt;
    uint32_t now;

    taskENTER_CRITICAL();

    nav = nav_shared;

    yaw = yaw_value;
    yaw_ok = yaw_ready;
    yt = yaw_tick;

    now = HAL_GetTick();

    taskEXIT_CRITICAL();

    uint32_t age = (uint32_t)(now - nav.tick);

    pos_hold.origin_lat = nav.lat0;
    pos_hold.origin_lon = nav.lon0;

    pos_hold.gps_tick = nav.tick;

    pos_hold.ready =
        nav.ready && age <= H_NAV_MAX_MS;

    /* Du doan vi tri giua cac lan GPS cap nhat. */
    float ahead =
        fminf(age * 0.001f, H_NAV_MAX_MS * 0.001f);

    float n = nav.n + nav.vn * ahead;
    float e = nav.e + nav.ve * ahead;

    pos_hold.north = n;
    pos_hold.east = e;

    pos_hold.velocity_north = nav.vn;
    pos_hold.velocity_east = nav.ve;

    if (roll_deg == NULL ||
        pitch_deg == NULL ||
        roll_deg == pitch_deg ||
        !isfinite(*roll_deg) ||
        !isfinite(*pitch_deg) ||
        !isfinite(dt) ||
        dt <= 0.0f ||
        dt > 0.05f)
    {
        inactive(HOLD_BAD_INPUT);
        return;
    }

    pos_hold.roll_deg = *roll_deg;
    pos_hold.pitch_deg = *pitch_deg;

    /* Cac nhanh return nay giu nguyen lenh tay. */
    if (!enabled || !armed)
    {
        inactive(HOLD_OFF);
        return;
    }

    if (!pos_hold.ready)
    {
        inactive(HOLD_WAIT_GPS);
        return;
    }

    if (!yaw_ok ||
        (uint32_t)(now - yt) > H_YAW_MAX_MS)
    {
        inactive(HOLD_WAIT_YAW);
        return;
    }

    float right =
        stick(*roll_deg / (H_ROLL_SIGN * H_MANUAL_ROLL));

    float forward =
        stick(-*pitch_deg / (H_PITCH_SIGN * H_MANUAL_PITCH));

    limit_vector(&forward, &right, 1.0f);

    uint8_t moving =
        forward != 0.0f || right != 0.0f;

    /* Khi moi bat hoac sau mat du lieu:
       cho can ve tam roi moi chot diem. */
    if (!acquired)
    {
        if (moving)
        {
            inactive(HOLD_WAIT_CENTER);
            return;
        }

        target_n = n;
        target_e = e;

        reference_vn = nav.vn;
        reference_ve = nav.ve;

        limit_vector(
            &reference_vn,
            &reference_ve,
            H_MAX_SPEED);

        acquired = 1u;
    }

    float cy = cosf(yaw * H_RAD);
    float sy = sinf(yaw * H_RAD);

    /* Huong di chuyen xoay theo dau drone. */
    float desired_n =
        H_MAX_SPEED * (cy * forward - sy * right);

    float desired_e =
        H_MAX_SPEED * (sy * forward + cy * right);

    float dn = desired_n - reference_vn;
    float de = desired_e - reference_ve;

    /* Gioi han gia toc cua quy dao muc tieu. */
    limit_vector(&dn, &de, H_REF_ACCEL * dt);

    float old_n = reference_vn;
    float old_e = reference_ve;

    reference_vn += dn;
    reference_ve += de;

    target_n += 0.5f * (old_n + reference_vn) * dt;
    target_e += 0.5f * (old_e + reference_ve) * dt;

    float speed = length(reference_vn, reference_ve);

    /* Gioi han muc tieu chay qua xa ve phia truoc.
       Khong xoa sai lech ngang cua quy dao. */
    if (speed > 0.001f)
    {
        float un = reference_vn / speed;
        float ue = reference_ve / speed;

        float lead =
            (target_n - n) * un +
            (target_e - e) * ue;

        if (lead > H_MAX_LEAD)
        {
            target_n -= (lead - H_MAX_LEAD) * un;
            target_e -= (lead - H_MAX_LEAD) * ue;
        }
    }

    /* Position P -> van toc dich. */
    float vn =
        reference_vn + H_POS_P * (target_n - n);

    float ve =
        reference_ve + H_POS_P * (target_e - e);

    limit_vector(&vn, &ve, H_MAX_SPEED);

    float en = vn - nav.vn;
    float ee = ve - nav.ve;

    /* Velocity PI -> gia toc. */
    float in = integral_n + H_VEL_I * en * dt;
    float ie = integral_e + H_VEL_I * ee * dt;

    limit_vector(&in, &ie, H_I_LIMIT);

    float accel_limit = fminf(
        H_MAX_ACCEL,
        H_G * tanf(H_MAX_TILT_DEG * H_RAD));

    float an = dn / dt + H_VEL_P * en + in;
    float ae = de / dt + H_VEL_P * ee + ie;

    /* Chong tich phan tang khi dau ra bao hoa. */
    if (length(an, ae) <= accel_limit ||
        an * en + ae * ee < 0.0f)
    {
        integral_n = in;
        integral_e = ie;
    }

    an = dn / dt + H_VEL_P * en + integral_n;
    ae = de / dt + H_VEL_P * ee + integral_e;

    limit_vector(&an, &ae, accel_limit);

    /* Bac/Dong -> truoc/phai cua drone. */
    float af = cy * an + sy * ae;
    float ar = -sy * an + cy * ae;

    /* Gia toc -> goc nghieng. */
    *roll_deg =
        H_ROLL_SIGN *
        atan2f(ar, sqrtf(H_G * H_G + af * af)) *
        H_DEG;

    *pitch_deg =
        -H_PITCH_SIGN *
        atan2f(af, H_G) *
        H_DEG;

    pos_hold.target_north = target_n;
    pos_hold.target_east = target_e;

    pos_hold.roll_deg = *roll_deg;
    pos_hold.pitch_deg = *pitch_deg;

    pos_hold.active = 1u;

    pos_hold.mode =
        moving ? HOLD_MOVE :
        ((speed > 0.02f ||
          length(nav.vn, nav.ve) > 0.25f)
            ? HOLD_BRAKE
            : HOLD_LOCK);
}

package ra.scan3d.probe;

import android.app.Notification;
import android.app.NotificationChannel;
import android.app.NotificationManager;
import android.app.Service;
import android.content.Context;
import android.content.Intent;
import android.content.pm.ServiceInfo;
import android.os.Build;
import android.os.IBinder;
import android.os.PowerManager;

/**
 * Держит приложение «на переднем плане», пока идёт работа после съёмки (модель, архивы, уточнение, с 0.25).
 * Сама работа идёт в потоке записи экрана съёмки; служба нужна, чтобы телефон не усыпил и не притормозил
 * приложение, когда экран гаснет или открыто другое приложение: на стуле 03.12 (скан №9) уточнение шло
 * 38 минут, а на компьютере то же самое считается за минуту. Значок в шторке — «Scan3D: обрабатываю съёмку».
 */
public class WorkService extends Service {
    private static final String CH = "work";
    private PowerManager.WakeLock wake;

    /** Включить (из потока записи после «Стоп»); не вышло — работа пойдёт и так, только без защиты от сна. */
    static void start(Context c) {
        try {
            c.startForegroundService(new Intent(c, WorkService.class));
        } catch (Throwable ignored) {
        }
    }

    static void stop(Context c) {
        try {
            c.stopService(new Intent(c, WorkService.class));
        } catch (Throwable ignored) {
        }
    }

    @Override
    public int onStartCommand(Intent intent, int flags, int startId) {
        NotificationManager nm = getSystemService(NotificationManager.class);
        if (nm != null && nm.getNotificationChannel(CH) == null)
            nm.createNotificationChannel(new NotificationChannel(CH, "Обработка съёмки", NotificationManager.IMPORTANCE_LOW));
        Notification n = new Notification.Builder(this, CH)
                .setSmallIcon(android.R.drawable.stat_notify_sync)
                .setContentTitle("Scan3D: обрабатываю съёмку")
                .setContentText("Сохраняю и уточняю модель — до 7 минут")
                .setOngoing(true)
                .build();
        try {
            if (Build.VERSION.SDK_INT >= 34) startForeground(1, n, ServiceInfo.FOREGROUND_SERVICE_TYPE_SPECIAL_USE);
            else startForeground(1, n);
        } catch (Throwable t) {
            stopSelf();
            return START_NOT_STICKY;
        }
        if (wake == null) {
            PowerManager pm = getSystemService(PowerManager.class);
            if (pm != null) {
                wake = pm.newWakeLock(PowerManager.PARTIAL_WAKE_LOCK, "scan3d:work");
                wake.acquire(10 * 60_000L);   // не дольше 10 минут, даже если что-то пойдёт не так
            }
        }
        return START_NOT_STICKY;
    }

    @Override
    public void onDestroy() {
        if (wake != null && wake.isHeld()) wake.release();
        wake = null;
        super.onDestroy();
    }

    @Override
    public IBinder onBind(Intent intent) {
        return null;
    }
}

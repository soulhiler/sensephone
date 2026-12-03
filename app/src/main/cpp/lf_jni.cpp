// Мост Java ↔ ядро живой модели.
#include <jni.h>

#include <atomic>

#include "lf_engine.h"
#include "lf_refine.h"

using lf::Engine;

static Engine* E(jlong h) { return reinterpret_cast<Engine*>(h); }

extern "C" {

JNIEXPORT jlong JNICALL Java_ra_scan3d_probe_LiveFusion_nCreate(JNIEnv* env, jclass, jint w, jint h, jdouble fx, jdouble fy,
                                                                 jdouble cx, jdouble cy, jdouble focusM, jdouble expNs,
                                                                 jint orient, jstring dir, jint volN, jint threads,
                                                                 jboolean anchors) {
    lf::Config c;
    c.w = w; c.h = h; c.fx = fx; c.fy = fy; c.cx = cx; c.cy = cy;
    c.focusM = focusM;
    c.expNs = expNs;
    c.sensorOrientation = orient;
    const char* d = env->GetStringUTFChars(dir, nullptr);
    c.workDir = d ? d : "";
    if (d) env->ReleaseStringUTFChars(dir, d);
    c.volN = volN;
    c.threads = threads;
    c.anchors = anchors == JNI_TRUE;
    return reinterpret_cast<jlong>(new Engine(c));
}

JNIEXPORT void JNICALL Java_ra_scan3d_probe_LiveFusion_nGyro(JNIEnv*, jclass, jlong h, jlong t, jfloat x, jfloat y, jfloat z) {
    E(h)->gyro(t, x, y, z);
}

JNIEXPORT void JNICALL Java_ra_scan3d_probe_LiveFusion_nSetUp(JNIEnv*, jclass, jlong h, jdouble x, jdouble y, jdouble z) {
    E(h)->setUp(x, y, z);
}

JNIEXPORT jboolean JNICALL Java_ra_scan3d_probe_LiveFusion_nFrame(JNIEnv* env, jclass, jlong h, jlong t, jobject y, jint ys,
                                                                   jobject u, jobject v, jint uvs, jint uvps) {
    auto* Y = static_cast<const uint8_t*>(env->GetDirectBufferAddress(y));
    auto* U = u ? static_cast<const uint8_t*>(env->GetDirectBufferAddress(u)) : nullptr;
    auto* V = v ? static_cast<const uint8_t*>(env->GetDirectBufferAddress(v)) : nullptr;
    if (!Y) return JNI_FALSE;
    return E(h)->frame(t, Y, ys, U, V, uvs, uvps) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT jdoubleArray JNICALL Java_ra_scan3d_probe_LiveFusion_nStatus(JNIEnv* env, jclass, jlong h) {
    lf::Status s = E(h)->status();
    double v[] = {(double)s.state, s.fps, (double)s.tracks, (double)s.mapTracks, (double)s.mapPoints, (double)s.kfs,
                  (double)s.depthMaps, (double)s.verts, (double)s.tris, s.msTrack, s.msDepth, s.msFuse, s.msMesh,
                  (double)s.meshVersion, s.focusM, s.volSide, (double)s.axis, (double)s.dropped, (double)s.frames,
                  (double)s.lostFrames, s.initParallax, (double)s.anchors, s.anchorFixMm};
    jsize n = (jsize)(sizeof v / sizeof v[0]);
    jdoubleArray a = env->NewDoubleArray(n);
    env->SetDoubleArrayRegion(a, 0, n, v);
    return a;
}

// Снимок-якорь сделан в момент t (середина выдержки, часы гироскопа); его номер — как в имени файла.
JNIEXPORT void JNICALL Java_ra_scan3d_probe_LiveFusion_nAnchorPhoto(JNIEnv*, jclass, jlong h, jint id, jlong t) {
    E(h)->anchorPhoto(id, t);
}

// Положения снимков по их общему расчёту: на каждый номер — 9 чисел поворота (мир → камера) и центр камеры.
JNIEXPORT void JNICALL Java_ra_scan3d_probe_LiveFusion_nSetAnchors(JNIEnv* env, jclass, jlong h, jintArray ids,
                                                                    jdoubleArray r9, jdoubleArray c3) {
    jsize n = env->GetArrayLength(ids);
    if (n <= 0 || env->GetArrayLength(r9) < n * 9 || env->GetArrayLength(c3) < n * 3) return;
    std::vector<jint> id(n);
    std::vector<double> R((size_t)n * 9), C((size_t)n * 3);
    env->GetIntArrayRegion(ids, 0, n, id.data());
    env->GetDoubleArrayRegion(r9, 0, n * 9, R.data());
    env->GetDoubleArrayRegion(c3, 0, n * 3, C.data());
    E(h)->setAnchorPoses(std::vector<int>(id.begin(), id.end()), R, C);
}

JNIEXPORT jboolean JNICALL Java_ra_scan3d_probe_LiveFusion_nPose(JNIEnv* env, jclass, jlong h, jdoubleArray out) {
    double R[9], t[3];
    bool ok = E(h)->pose(R, t);
    double v[12];
    for (int i = 0; i < 9; i++) v[i] = R[i];
    for (int i = 0; i < 3; i++) v[9 + i] = t[i];
    env->SetDoubleArrayRegion(out, 0, 12, v);
    return ok ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT jfloatArray JNICALL Java_ra_scan3d_probe_LiveFusion_nTracks(JNIEnv* env, jclass, jlong h) {
    std::vector<float> p;
    E(h)->trackPoints(p);
    jfloatArray a = env->NewFloatArray((jsize)p.size());
    if (!p.empty()) env->SetFloatArrayRegion(a, 0, (jsize)p.size(), p.data());
    return a;
}

// out[0] — float[] вершин (по 10 чисел: место, нормаль, цвет, изученность), out[1] — int[] треугольников. Возвращает номер версии сетки.
JNIEXPORT jint JNICALL Java_ra_scan3d_probe_LiveFusion_nMesh(JNIEnv* env, jclass, jlong h, jint known, jobjectArray out) {
    std::vector<float> v;
    std::vector<uint32_t> f;
    int ver = E(h)->meshCopy(known, v, f);
    if (ver == known) return known;
    jfloatArray va = env->NewFloatArray((jsize)v.size());
    if (!v.empty()) env->SetFloatArrayRegion(va, 0, (jsize)v.size(), v.data());
    jintArray fa = env->NewIntArray((jsize)f.size());
    if (!f.empty()) env->SetIntArrayRegion(fa, 0, (jsize)f.size(), reinterpret_cast<const jint*>(f.data()));
    env->SetObjectArrayElement(out, 0, va);
    env->SetObjectArrayElement(out, 1, fa);
    env->DeleteLocalRef(va);
    env->DeleteLocalRef(fa);
    return ver;
}

JNIEXPORT jdoubleArray JNICALL Java_ra_scan3d_probe_LiveFusion_nVolume(JNIEnv* env, jclass, jlong h) {
    double v[7];
    E(h)->volume(v);
    E(h)->upWorld(v + 4);
    jdoubleArray a = env->NewDoubleArray(7);
    env->SetDoubleArrayRegion(a, 0, 7, v);
    return a;
}

JNIEXPORT jstring JNICALL Java_ra_scan3d_probe_LiveFusion_nFinish(JNIEnv* env, jclass, jlong h) {
    std::string s = E(h)->finish();
    return env->NewStringUTF(s.c_str());
}

JNIEXPORT void JNICALL Java_ra_scan3d_probe_LiveFusion_nDestroy(JNIEnv*, jclass, jlong h) {
    delete E(h);
}

static std::atomic<bool> g_refineCancel{false};

// Прервать идущее уточнение (из любого потока): оно вернётся на следующем кадре, модель не запишет.
JNIEXPORT void JNICALL Java_ra_scan3d_probe_LiveFusion_nRefineCancel(JNIEnv*, jclass) {
    g_refineCancel = true;
}

// Уточнение модели после съёмки (lf_refine): положения кадров по снимкам → глубина заново → модель заново.
// progress — объект с методом step(int done, int total); вызывается в этом же потоке.
JNIEXPORT jstring JNICALL Java_ra_scan3d_probe_LiveFusion_nRefine(JNIEnv* env, jclass, jstring kfDir, jstring logPath,
                                                                   jstring poses, jstring out, jint threads, jdoubleArray up,
                                                                   jobject progress) {
    auto str = [env](jstring s) {
        if (!s) return std::string();
        const char* c = env->GetStringUTFChars(s, nullptr);
        std::string r = c ? c : "";
        if (c) env->ReleaseStringUTFChars(s, c);
        return r;
    };
    lf::RefineIn in;
    in.kfDir = str(kfDir);
    in.logPath = str(logPath);
    in.posesCsv = str(poses);
    in.outPly = str(out);
    in.threads = threads > 0 ? threads : 4;
    if (up && env->GetArrayLength(up) >= 3) env->GetDoubleArrayRegion(up, 0, 3, in.up);
    g_refineCancel = false;
    in.cancel = &g_refineCancel;
    jmethodID mid = nullptr;
    if (progress) mid = env->GetMethodID(env->GetObjectClass(progress), "step", "(II)V");
    if (mid) in.progress = [env, progress, mid](int d, int t) { env->CallVoidMethod(progress, mid, d, t); };
    bool ok = false;
    std::string r = lf::refineScan(in, &ok);
    return env->NewStringUTF(r.c_str());
}

} // extern "C"

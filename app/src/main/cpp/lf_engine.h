// Живая модель: слежение по видео + гироскоп, ключевые кадры, глубина, объём, сетка.
// Два потока: слежение (каждый кадр) и построение (каждый ключевой кадр).
#pragma once
#include <atomic>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "lf_dense.h"
#include "lf_align.h"
#include "lf_geom.h"
#include "lf_image.h"

namespace lf {

struct Config {
    int w = 640, h = 480;
    double fx = 464, fy = 464, cx = 319.5, cy = 239.5;
    double focusM = 0;        // расстояние до предмета по фокусу, м (0 — неизвестно)
    double expNs = 0;         // выдержка кадра, нс (для оценки смаза по гироскопу; 0 — без учёта)
    int sensorOrientation = 90;
    std::string workDir;      // куда писать журнал, ключевые кадры и модель
    bool sync = false;        // всё в вызывающем потоке (для проверки на компьютере)
    int volN = 128;           // ячеек объёма по стороне
    int threads = 4;
    bool saveKF = true;
    bool anchors = false;     // будут снимки-якоря: хранить вплавленные карты, чтобы вплавить их заново
};

struct Status {
    int state = 0;            // 0 ждёт, 1 начало (нужно сдвинуться), 2 слежение, 3 потерял
    double fps = 0;
    int tracks = 0, mapTracks = 0, mapPoints = 0, kfs = 0, depthMaps = 0, verts = 0, tris = 0;
    double msTrack = 0, msDepth = 0, msFuse = 0, msMesh = 0;
    int meshVersion = 0;
    double focusM = 0, volSide = 0;
    int axis = -1, dropped = 0, frames = 0, lostFrames = 0;
    double initParallax = 0;
    int anchors = 0;          // снимков-якорей, по которым поправлен дрейф
    double anchorFixMm = 0;   // наибольшая поправка положения по якорям, мм
};

class Engine {
public:
    explicit Engine(const Config& c);
    ~Engine();
    void gyro(int64_t t, float x, float y, float z);
    void setUp(double ux, double uy, double uz);   // «вверх» в осях телефона
    // кадр YUV 420: U и V с шагом строки uvs и шагом точки uvps (1 или 2)
    bool frame(int64_t t, const uint8_t* Y, int ys, const uint8_t* U, const uint8_t* V, int uvs, int uvps);
    Status status();
    bool pose(double R[9], double t[3]);            // мир → камера сейчас
    void trackPoints(std::vector<float>& out);       // u v тип (1 — точка карты, 0 — кандидат)
    int meshCopy(int known, std::vector<float>& v, std::vector<uint32_t>& f);
    void volume(double out[4]);                      // центр и сторона
    void upWorld(double out[3]);
    void mapPointsCopy(std::vector<float>& xyzrgb);
    std::string finish();                            // дождаться построения, сохранить файлы, вернуть итог
    // Снимки-якоря: момент снимка (по часам гироскопа) — программа запоминает своё положение в этот момент;
    // позже расчёт по снимкам (OpenMVG) даёт их положения без дрейфа — по ним поправляется вся модель.
    void anchorPhoto(int id, int64_t t);
    void setAnchorPoses(const std::vector<int>& ids, const std::vector<double>& Rcw9, const std::vector<double>& C3);

private:
    struct FrameData {
        int64_t t = 0;
        ImgF gray;
        std::vector<uint8_t> rgbHalf;
        std::vector<uint8_t> u, v;   // цвет (половинное разрешение) — для полного цветного кадра ключевых
    };
    struct Track {
        P2 p;
        int mp = -1;
        int kfA = -1;
        P2 pa;
    };
    struct MapPt {
        V3 X;
        RayAcc acc;
        float rgb[3] = {0.5f, 0.5f, 0.5f};
        bool ok = true;
    };
    struct KeyFrame {
        int id = 0;
        int64_t t = 0;
        Pose P;
        double medDepth = 0;
        std::shared_ptr<const ImgF> half;            // уменьшенная яркость для глубины
        std::shared_ptr<std::vector<uint8_t>> rgb;
        std::shared_ptr<std::vector<uint8_t>> rgbFull;  // 640×480 — цвет модели
        double blurPx = 0;                           // смаз кадра по гироскопу
        M3 gyroPrev;                                 // поворот от прошлого ключевого кадра по гироскопу (оси камеры)
        bool gyroOk = false;
        std::shared_ptr<Pyr> pyr;                    // полная пирамида — только у последних, для возврата после потери
        std::vector<std::pair<int, P2>> mpObs;
    };
    struct Job {
        int kf = 0;
        DepthView ref;                               // положения скопированы: связка может их потом уточнить
        std::shared_ptr<std::vector<uint8_t>> rgb;
        std::shared_ptr<std::vector<uint8_t>> rgbFull;
        double blurPx = 0;
        std::vector<DepthView> src;
        double medDepth = 0;
        int64_t t = 0;
    };

    Config cfg_;
    Cam K_, Kh_;
    M3 Pcd_[4];
    int axis_ = 0;

    // гироскоп
    std::mutex gm_;
    std::deque<std::pair<int64_t, V3>> g_;
    M3 gyroBetween(int64_t t0, int64_t t1, bool* gap);
    double gyroRate(int64_t t);   // скорость поворота около момента t, рад/с

    // поток слежения
    std::thread trk_, map_;
    std::mutex fm_;
    std::condition_variable fcv_;
    std::unique_ptr<FrameData> pending_;
    bool stop_ = false, busy_ = false;
    void trackLoop();
    void process(FrameData& f);

    // состояние слежения (только поток слежения)
    int state_ = 0;
    Pyr prev_;
    int64_t prevT_ = 0, kf0T_ = 0;
    std::vector<Track> tracks_;
    std::vector<MapPt> mps_;
    std::vector<KeyFrame> kfs_;
    Pose cur_;
    V3 vel_;
    M3 Rdev0_;              // поворот телефона от первого ключевого кадра (для начала)
    int framesSinceKF_ = 0, mapAtKF_ = 0, initTries_ = 0;
    V3 volC_;
    double volSide_ = 0;
    V3 upDev_ = V3(0, 1, 0), upW_ = V3(0, 0, 0);
    Rng rng_;
    std::vector<std::pair<int64_t, Pose>> traj_;
    void startKF0(FrameData& f, const Pyr& pyr);
    bool tryInit(FrameData& f, const Pyr& pyr);
    void trackPose(FrameData& f, const Pyr& pyr, const M3& Rc, double dt);
    void relocalize(FrameData& f, const Pyr& pyr);
    void makeKeyframe(FrameData& f, const Pyr& pyr);
    void localBA();
    // якоря
    struct Anchor {
        int64_t t = 0;
        bool trkOk = false, sfmOk = false;
        Pose trk;        // положение по слежению в момент снимка
        M3 Rsfm;         // по расчёту снимков: мир → камера
        V3 Csfm;         // центр камеры
    };
    std::mutex am_;
    std::vector<std::pair<int, int64_t>> anchorReq_;
    std::map<int, Anchor> anchors_;
    bool anchorsDirty_ = false;
    void resolveAnchors();                 // поток слежения: положение по траектории в момент снимка
    bool poseAt(int64_t t, Pose& P) const; // по траектории, с переходом между кадрами
    Sim3 driftAt(int64_t t) const;         // проверочный искусственный дрейф
    struct FusedKF {                       // что вплавлено — чтобы вплавить заново с поправленными положениями
        int64_t t = 0;
        Pose P;
        Cam K;
        int w = 0, h = 0;
        std::vector<uint16_t> d;           // глубина, 0,1 мм (в масштабе слежения)
        std::vector<uint8_t> wt;           // вес ×100
        std::shared_ptr<std::vector<uint8_t>> rgb;  // цвет того же размера
        Sim3 F;                            // с какой поправкой вплавлено сейчас (слежение → модель)
    };
    std::vector<FusedKF> fused_;
    size_t fusedBytes_ = 0;
    bool oldAlign_ = std::getenv("LF_ALIGN_OLD") != nullptr; // для сравнения на компьютере
    AlignParams alignPrm_;
    // С 0.27 подгонка к модели только измеряется и пишется в журнал, но не применяется: на миске и коробке модель
    // без неё та же, а положения камер с ней дальше от правды, и поправка неустойчива (docs/hypotheses.md, Г-14).
    // LF_ALIGN_APPLY=1 — применять, как до 0.27 (для сравнения на компьютере).
    bool alignApply_ = std::getenv("LF_ALIGN_APPLY") != nullptr;
    // С 0.27 — фильтр согласия по прошлым картам перед вплавлением (Г-13); допуск — доля глубины, LF_SUPPORT=0 — без него
    float supportTol_ = std::getenv("LF_SUPPORT") ? (float)std::atof(std::getenv("LF_SUPPORT")) : 0.015f;
    struct SupportPast {
        ImgF d;
        Cam K;
        Pose P;
    };
    std::deque<SupportPast> supportPast_;   // последние карты (в масштабе и системе слежения), до 12
    long long supportPts_ = 0, supportKept_ = 0;
    double wTypSum_ = 0;   // обычный вес вплавленной карты — для порога «ячейку модели уже видели»
    int wTypN_ = 0;
    bool refuseOff_ = false;               // памяти на хранение карт не хватило — якоря больше не применяются
    // Расхождение «модель по якорям» против «модель как построена» у каждого якоря, разложенное около центра
    // объёма (поворот, масштаб, сдвиг центра) — его сглаживаем по времени и прикладываем ко всем картам.
    struct AnchorDelta { int64_t t; V3 lr; double ls; V3 tau; double w; };
    std::vector<AnchorDelta> deltas_;
    bool anchorMode_ = false;
    Sim3 deltaAt(int64_t t) const;
    bool fusedAt(int64_t t, Sim3& F) const;  // поправка вплавленных карт около момента t
    bool rebuildAnchors();                 // поток построения: поправки по якорям
    void refuse();                         // вплавить всё заново с поправками
    mutable std::vector<std::pair<int64_t, Sim3>> driftTraj_; // накопленный искусственный дрейф по траектории
    double driftTest_ = 0;           // для проверки на компьютере: искусственный дрейф (LF_DRIFT)
    void dispatchDepth(int kfIndex);
    double medianDepthNow();

    // поток построения
    std::mutex jm_;
    std::condition_variable jcv_;
    std::deque<Job> jobs_;
    bool mapStop_ = false;
    void mapLoop();
    void runJob(Job& j);
    Volume vol_;
    bool volInit_ = false;
    double lastMeshMs_ = 0;
    Sim3 corr_;                      // поправка дрейфа: слежение → модель (только поток построения)
    Sim3 corrShown_;                 // её копия для показа (под sm_)
    int aligned_ = 0, alignRejected_ = 0;
    bool alignToModel(const ImgF& depth, const Cam& K, const Pose& P, Sim3& T, double* before, double* after, int* used);
    int sinceMesh_ = 0;
    void publishMesh(float minW);

    // общее для показа
    std::mutex sm_;
    Status st_;
    Pose shownPose_;
    bool poseOk_ = false;
    std::vector<float> shownTracks_;
    std::mutex mm_;
    Mesh mesh_;
    int meshVer_ = 0;
    std::vector<double> fpsT_;

    FILE* log_ = nullptr;
    void logf(const char* fmt, ...);
    std::atomic<int> depthMaps_{0}, dropped_{0}, frames_{0};
    std::atomic<bool> finished_{false};
};

} // namespace lf

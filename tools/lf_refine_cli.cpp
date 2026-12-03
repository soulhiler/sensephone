// Уточнение модели вне телефона — тот же код, что в приложении (lf_refine): для проверки на разборах.
// Запуск: lf_refine_cli <папка kf> <live_log.txt> <положения.csv: id, R (9, мир→камера), C (3)> <модель.ply> [потоков]
#include <cstdio>
#include <cstdlib>

#include "lf_refine.h"

int main(int argc, char** argv) {
    if (argc < 5) {
        std::fprintf(stderr, "lf_refine_cli <папка kf> <live_log.txt> <положения.csv> <модель.ply> [потоков]\n");
        return 2;
    }
    lf::RefineIn in;
    in.kfDir = argv[1];
    in.logPath = argv[2];
    in.posesCsv = argv[3];
    in.outPly = argv[4];
    in.threads = argc > 5 ? std::atoi(argv[5]) : 4;
    if (const char* w = std::getenv("LF_MINW")) in.minW = (float)std::atof(w);
    in.progress = [](int d, int t) { if (d % 60 == 0 || d == t) std::printf("  %d/%d\n", d, t); };
    bool ok = false;
    std::string r = lf::refineScan(in, &ok);
    std::printf("%s\n", r.c_str());
    return ok ? 0 : 1;
}

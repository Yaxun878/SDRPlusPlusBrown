// Digital Scanner: varre uma faixa, decodifica DMR/P25 (modo DSD) e exporta CSV.
// Requer o modulo ch_extravhf_decoder com os comandos scan_reset / scan_status.
#include <imgui.h>
#include <module.h>
#include <core.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <gui/tuner.h>
#include <signal_path/signal_path.h>
#include "../../../decoder_modules/radio/src/radio_interface.h"
#include <config.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <thread>
#include <tuple>
#include <vector>

SDRPP_MOD_INFO{
    /* Name:            */ "digital_scanner",
    /* Description:     */ "DMR/P25 range scanner with CSV export",
    /* Author:          */ "community",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ 1
};

#define DSD_DEMOD_ID 0x1301

ConfigManager config; // digital_scanner_config.json

struct Station {
    double freq;
    bool dmr;
    int ts;   // 1 ou 2 (DMR), 0 em P25
    int cc;   // -1 = ainda nao decodificado
    int nac;  // -1 em DMR
    int tg = 0;
    int src = 0;
    std::string activity;
    std::string firstSeen;
    std::string lastSeen;
    int hits = 0;
    int savedHits = 0;      // hits already added to savedPath
    std::string savedPath;
};

class DigitalScannerModule : public ModuleManager::Instance {
public:
    DigitalScannerModule(std::string name) {
        this->name = name;
        std::string def = std::string(core::getRoot()) + "/scan_digital.csv";
#ifdef __ANDROID__
        def = "/storage/emulated/0/Download/scan_digital.csv"; // the app folder is private
#endif
        snprintf(csvPath, sizeof(csvPath), "%s", def.c_str());
        loadSettings();
        gui::menu.registerEntry(name, menuHandler, this, NULL);
    }

    ~DigitalScannerModule() {
        stop();
        gui::menu.removeEntry(name);
    }

    void postInit() {}
    void enable() { enabled = true; }
    void disable() {
        stop();
        enabled = false;
    }
    bool isEnabled() { return enabled; }

    // Comandos para automacao/teste (servidor HTTP de debug)
    std::string handleDebugCommand(const std::string& cmd, const std::string& args) override {
        if (cmd == "start") {
            if (!args.empty()) { sscanf(args.c_str(), "%lf,%lf,%lf,%f", &startMHz, &endMHz, &stepKHz, &threshold); }
            start();
        }
        else if (cmd == "stop") { stop(); }
        else if (cmd == "export") {
            if (!args.empty()) { snprintf(csvPath, sizeof(csvPath), "%s", args.c_str()); }
            exportCsv();
        }
        else { return "{}"; }
        std::lock_guard<std::mutex> lck(dataMtx);
        json r = { { "running", running.load() }, { "stations", stations.size() }, { "status", status }, { "level", level.load() } };
        return r.dump();
    }

private:
    json settings() {
        return { { "mode", modeId }, { "start", startMHz }, { "end", endMHz }, { "step", stepKHz },
                 { "settle", settleMs }, { "dwell", dwellMs }, { "threshold", threshold },
                 { "excelBr", excelBr }, { "csvPath", std::string(csvPath) } };
    }

    void loadSettings() {
        config.acquire();
        json c = config.conf.contains(name) ? config.conf[name] : json::object();
        config.release();
        modeId = std::clamp<int>(c.value("mode", modeId), 0, 1);
        startMHz = c.value("start", startMHz);
        endMHz = c.value("end", endMHz);
        stepKHz = c.value("step", stepKHz);
        settleMs = std::clamp<int>(c.value("settle", settleMs), 50, 5000);
        dwellMs = std::clamp<int>(c.value("dwell", dwellMs), 300, 30000);
        threshold = c.value("threshold", threshold);
        excelBr = c.value("excelBr", excelBr);
        std::string path = c.value("csvPath", std::string(csvPath));
        snprintf(csvPath, sizeof(csvPath), "%s", path.c_str());
        saved = settings();
    }

    // UI thread only
    void saveSettings() {
        json now = settings();
        if (now == saved) { return; }
        saved = now;
        config.acquire();
        config.conf[name] = now;
        config.release(true);
    }

    static std::string stampedPath(const std::string& path) {
        std::string stamp = now();
        std::replace(stamp.begin(), stamp.end(), ' ', '_');
        std::replace(stamp.begin(), stamp.end(), ':', '-');
        return path.substr(0, path.rfind(".csv")) + "_" + stamp + ".csv";
    }

    // Writes the list to the CSV while scanning. A busy file (open in Excel) is
    // retried later; a file that cannot be merged is left alone.
    void autoSave() {
        std::lock_guard<std::mutex> lck(dataMtx);
        newStation = false;
        if (stations.empty()) { return; }
        size_t count = 0;
        bool ok = saveTo(savePath, count);
        std::vector<Row> rows;
        if (!ok && !readCsv(savePath, rows)) {
            savePath = stampedPath(savePath);
            snprintf(csvPath, sizeof(csvPath), "%s", savePath.c_str());
            ok = saveTo(savePath, count);
        }
        unsaved = !ok;
        status = ok ? ("Gravado: " + std::to_string(count) + " linha(s) em " + savePath)
                    : "NAO GRAVOU (arquivo aberto ou pasta sem permissao). Vou tentar de novo";
    }

    static std::string now() {
        std::time_t t = std::time(nullptr);
        std::tm tm{};
#ifdef _WIN32
        localtime_s(&tm, &t);
#else
        localtime_r(&t, &tm);
#endif
        char buf[32];
        std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tm);
        return buf;
    }

    void setStatus(const std::string& s) {
        std::lock_guard<std::mutex> lck(dataMtx);
        status = s;
    }

    void start() {
        if (running) { return; }
        stop(); // junta uma thread que tenha terminado sozinha

        if (endMHz <= startMHz || stepKHz <= 0) {
            setStatus("Faixa ou passo invalido");
            return;
        }
        vfo = gui::waterfall.selectedVFO;
        if (vfo.empty()) {
            setStatus("Selecione um VFO (Radio)");
            return;
        }
        if (!gui::mainWindow.isPlaying()) {
            setStatus("Aperte Play no SDR++ antes");
            return;
        }
        decoder = nullptr;
        for (auto& [instName, inst] : core::moduleManager.instances) {
            if (core::moduleManager.getInstanceModuleName(instName) == "ch_extravhf_decoder") {
                decoder = inst.instance;
                break;
            }
        }
        if (!decoder) {
            setStatus("Modulo ch_extravhf_decoder nao carregado");
            return;
        }

        // Coloca o radio no modo DSD (feito aqui, na thread da interface)
        int mode = DSD_DEMOD_ID;
        core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_SET_MODE, &mode, NULL);
        if (decoder->handleDebugCommand("scan_reset", vfo) == "{}") {
            setStatus("Modo DSD indisponivel (decoder antigo?)");
            return;
        }

        saveSettings();
        savePath = csvPath;
        running = true;
        worker = std::thread(&DigitalScannerModule::run, this);
    }

    void stop() {
        running = false;
        if (worker.joinable()) { worker.join(); }
    }

    // Espera em fatias curtas para o Stop responder logo
    bool wait(int ms) {
        for (int t = 0; t < ms && running; t += 20) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        return running;
    }

    // Pico do FFT dentro do canal. -INFINITY se nao houver dados.
    float channelLevel(double freq) {
        int width = 0;
        float* data = gui::waterfall.acquireLatestFFT(width);
        if (!data) { return -INFINITY; }
        double wfWidth = gui::waterfall.getViewBandwidth();
        double wfStart = gui::waterfall.getViewOffset() + gui::waterfall.getCenterFrequency() - wfWidth / 2.0;
        double half = (std::min<double>)(stepKHz * 1000.0, 12500.0) * 0.35;
        int lo = std::clamp<int>((freq - half - wfStart) * width / wfWidth, 0, width - 1);
        int hi = std::clamp<int>((freq + half - wfStart) * width / wfWidth, 0, width - 1);
        float max = -INFINITY;
        for (int i = lo; i <= hi; i++) { max = (std::max)(max, data[i]); }
        gui::waterfall.releaseLatestFFT();
        return max;
    }

    void run() {
        const bool dmr = (modeId == 0);
        const double start = std::round(startMHz * 1e6);
        const double step = stepKHz * 1000.0;
        const int channels = (int)std::floor((std::round(endMHz * 1e6) - start) / step + 1e-6) + 1;

        for (int ch = 0; running; ch = (ch + 1) % channels) {
            if (ch == 0) { cycle++; }
            double freq = start + ch * step;
            current = freq;
            tuner::normalTuning(vfo, freq);
            if (!wait(settleMs)) { break; }

            // Canal sem portadora: passa direto
            float peak = -INFINITY;
            for (int i = 0; i < 6 && running; i++) {
                peak = (std::max)(peak, channelLevel(freq));
                wait(20);
            }
            level = peak;
            if (peak < threshold) { continue; }

            decoder->handleDebugCommand("scan_reset", vfo);
            int limit = dwellMs;
            for (int t = 0; t < limit && running; t += 100) {
                if (!wait(100)) { break; }
                auto st = json::parse(decoder->handleDebugCommand("scan_status", vfo), nullptr, false);
                if (st.is_discarded() || !st.contains("nac")) { continue; }
                record(freq, dmr, st);
                if (newStation) { autoSave(); } // nova estacao: grava na hora
            }
            // Uma passada por canal ativo conta como uma deteccao
            {
                std::lock_guard<std::mutex> lck(dataMtx);
                for (auto& [key, s] : stations) {
                    if (s.freq == freq && s.dmr == dmr && seenNow.count(key)) { s.hits++; }
                }
                if (!seenNow.empty()) { unsaved = true; }
                seenNow.clear();
            }
            if (unsaved) { autoSave(); }
        }
        if (unsaved) { autoSave(); }
        running = false;
    }

    using Key = std::tuple<long long, bool, int, int>; // freq, dmr, ts, cc/nac

    void record(double freq, bool dmr, const json& st) {
        std::lock_guard<std::mutex> lck(dataMtx);
        long long hz = std::llround(freq);
        auto upsert = [&](int ts, int code) -> Station& {
            Key key{ hz, dmr, ts, code };
            auto& s = stations[key];
            if (s.firstSeen.empty()) {
                s.freq = freq;
                s.dmr = dmr;
                s.ts = ts;
                s.cc = dmr ? code : -1;
                s.nac = dmr ? -1 : code;
                s.firstSeen = now();
                newStation = true;
            }
            s.lastSeen = now();
            seenNow[key] = true;
            return s;
        };

        if (!dmr) {
            int nac = st.value("nac", -1);
            if (nac >= 0) { upsert(0, nac).activity = "P25 Fase 1"; }
            return;
        }
        for (int i = 0; i < 2; i++) {
            std::string n = std::to_string(i);
            int cc = st.value("cc" + n, -1);
            int voice = st.value("voice" + n, 0);
            int data = st.value("data" + n, 0);
            // Sem CC, so registra com voz repetida (evita falso positivo)
            if (cc < 0 && voice < 2) { continue; }

            Key unknown{ hz, true, i + 1, -1 };
            if (cc >= 0) {
                stations.erase(unknown);
                seenNow.erase(unknown);
            }
            else {
                // Ja conhecemos o CC deste slot: nao cria linha "CC ?"
                auto it = stations.lower_bound(Key{ hz, true, i + 1, 0 });
                if (it != stations.end() && std::get<0>(it->first) == hz && std::get<1>(it->first) && std::get<2>(it->first) == i + 1) {
                    cc = std::get<3>(it->first);
                }
            }
            auto& s = upsert(i + 1, cc);
            if (voice > 0) { s.activity = "Voz"; }
            else if (data > 0 && s.activity != "Voz") { s.activity = "Dados/Controle"; }
            else if (s.activity.empty()) { s.activity = "Idle"; }
            int tg = st.value("tg" + n, 0);
            if (tg) {
                s.tg = tg;
                s.src = st.value("src" + n, 0);
            }
        }
    }

    static constexpr int COLS = 11;
    using Row = std::array<std::string, COLS>;
    static constexpr const char* HEADER[COLS] = { "frequencia_mhz", "modo", "timeslot", "color_code", "nac",
        "talkgroup", "id_origem", "atividade", "primeira_vez", "ultima_vez", "deteccoes" };

    static std::vector<std::string> split(const std::string& line, char sep) {
        std::vector<std::string> out(1);
        for (char c : line) {
            if (c == sep) { out.emplace_back(); }
            else if (c != '\r') { out.back() += c; }
        }
        return out;
    }

    static std::string formatFreq(double mhz) {
        char buf[32];
        snprintf(buf, sizeof(buf), "%.5f", mhz);
        return buf;
    }

    // Reads a CSV written by this module (either separator). Returns false if the
    // file exists but has another layout, so that it is never overwritten.
    static bool readCsv(const std::string& path, std::vector<Row>& rows) {
        std::error_code ec;
        if (!std::filesystem::exists(path, ec)) { return true; }
        std::ifstream f(path);
        std::string line;
        if (!f) { return false; }
        if (!std::getline(f, line)) { return true; }
        if (line.rfind("\xEF\xBB\xBF", 0) == 0) { line.erase(0, 3); }
        const char sep = (line.find(';') != std::string::npos) ? ';' : ',';
        auto head = split(line, sep);
        if (head.size() != COLS || !std::equal(head.begin(), head.end(), HEADER)) { return false; }
        while (std::getline(f, line)) {
            auto v = split(line, sep);
            if (v.size() == 1 && v[0].empty()) { continue; }
            if (v.size() != COLS) { return false; }
            Row r;
            std::copy(v.begin(), v.end(), r.begin());
            std::replace(r[0].begin(), r[0].end(), ',', '.');
            r[0] = formatFreq(atof(r[0].c_str()));
            rows.push_back(r);
        }
        return true;
    }

    // Adds new stations and updates the ones already in the file
    void merge(std::vector<Row>& rows, const std::string& path) {
        for (auto& [key, s] : stations) {
            Row n;
            n[0] = formatFreq(s.freq / 1e6);
            n[1] = s.dmr ? "DMR" : "P25";
            if (s.ts) { n[2] = "TS" + std::to_string(s.ts); }
            if (s.cc >= 0) { n[3] = std::to_string(s.cc); }
            if (s.nac >= 0) {
                char nac[16];
                snprintf(nac, sizeof(nac), "0x%03X", s.nac);
                n[4] = nac;
            }
            if (s.tg) { n[5] = std::to_string(s.tg); }
            if (s.src) { n[6] = std::to_string(s.src); }
            n[7] = s.activity;
            n[8] = s.firstSeen;
            n[9] = s.lastSeen;
            n[10] = std::to_string(s.hits);

            auto slot = [&](const Row& r) { return r[0] == n[0] && r[1] == n[1] && r[2] == n[2]; };
            auto it = std::find_if(rows.begin(), rows.end(), [&](const Row& r) { return slot(r) && r[3] == n[3] && r[4] == n[4]; });
            if (it == rows.end() && s.dmr) {
                // Same slot, Colour Code unknown on one of the two sides
                it = std::find_if(rows.begin(), rows.end(), [&](const Row& r) { return slot(r) && (r[3].empty() || n[3].empty()); });
            }
            if (it == rows.end()) {
                rows.push_back(n);
                continue;
            }
            Row& r = *it;
            const int added = (s.savedPath == path) ? s.hits - s.savedHits : s.hits;
            for (int i : { 3, 5, 6 }) {
                if (!n[i].empty()) { r[i] = n[i]; }
            }
            if (r[7] != "Voz") { r[7] = n[7]; }
            if (r[8].empty()) { r[8] = n[8]; }
            r[9] = n[9];
            r[10] = std::to_string(atoi(r[10].c_str()) + added);
        }
        std::stable_sort(rows.begin(), rows.end(), [](const Row& a, const Row& b) {
            return std::make_tuple(atof(a[0].c_str()), a[1], a[2]) < std::make_tuple(atof(b[0].c_str()), b[1], b[2]);
        });
    }

    bool saveTo(const std::string& path, size_t& count) {
        std::vector<Row> rows;
        if (!readCsv(path, rows)) { return false; }
        merge(rows, path);

        // Write to a temporary file first, so a failure keeps the old list
        const std::string tmp = path + ".tmp";
        std::ofstream f(tmp);
        const char sep = excelBr ? ';' : ',';
        for (int i = 0; i < COLS; i++) { f << (i ? std::string(1, sep) : "") << HEADER[i]; }
        f << "\n";
        for (auto r : rows) {
            if (excelBr) { std::replace(r[0].begin(), r[0].end(), '.', ','); }
            for (int i = 0; i < COLS; i++) { f << (i ? std::string(1, sep) : "") << r[i]; }
            f << "\n";
        }
        f.close();
        std::error_code ec;
        if (f) { std::filesystem::rename(tmp, path, ec); }
        if (!f || ec) {
            std::filesystem::remove(tmp, ec);
            return false;
        }
        for (auto& [key, s] : stations) {
            s.savedHits = s.hits;
            s.savedPath = path;
        }
        count = rows.size();
        return true;
    }

    void exportCsv() {
        std::lock_guard<std::mutex> lck(dataMtx);
        size_t count = 0;
        std::string path = csvPath;
        if (!saveTo(path, count)) {
            // File in use, without permission or changed by hand: keep it and
            // save under a new name
            path = stampedPath(path);
            if (!saveTo(path, count)) {
                status = "Nao consegui gravar o CSV";
                return;
            }
        }
        status = "CSV salvo: " + std::to_string(count) + " linha(s) em " + path;
    }

    static void menuHandler(void* ctx) {
        ((DigitalScannerModule*)ctx)->draw();
    }

    void draw() {
        float w = ImGui::GetContentRegionAvail().x;
        auto label = [&](const char* text) {
            ImGui::LeftLabel(text);
            ImGui::SetNextItemWidth(w - ImGui::GetCursorPosX());
        };
        const bool active = running;

        if (active) { ImGui::BeginDisabled(); }
        label("Modo");
        ImGui::Combo("##ds_mode", &modeId, "DMR\0P25 (Fase 1)\0");
        label("Inicio (MHz)");
        ImGui::InputDouble("##ds_start", &startMHz, 0, 0, "%.4f");
        label("Fim (MHz)");
        ImGui::InputDouble("##ds_end", &endMHz, 0, 0, "%.4f");
        label("Passo (kHz)");
        ImGui::InputDouble("##ds_step", &stepKHz, 0, 0, "%.2f");
        label("Sintonia (ms)");
        if (ImGui::InputInt("##ds_settle", &settleMs, 50, 100)) { settleMs = std::clamp(settleMs, 50, 5000); }
        label("Escuta (ms)");
        if (ImGui::InputInt("##ds_dwell", &dwellMs, 100, 500)) { dwellMs = std::clamp(dwellMs, 300, 30000); }
        if (active) { ImGui::EndDisabled(); }

        label("Limiar (dB)");
        ImGui::SliderFloat("##ds_thr", &threshold, -150.0f, 0.0f, "%.0f");

        if (!active) {
            if (ImGui::Button("Start##ds", ImVec2(w, 0))) { start(); }
        }
        else {
            if (ImGui::Button("Stop##ds", ImVec2(w, 0))) { stop(); }
            ImGui::Text("Ciclo %d | %.5f MHz", cycle.load(), current.load() / 1e6);
            ImGui::Text("Nivel do canal: %.0f dB", level.load());
        }

        std::unique_lock<std::mutex> lck(dataMtx);
        if (!status.empty()) { ImGui::TextWrapped("%s", status.c_str()); }
        ImGui::Text("Estacoes: %d", (int)stations.size());
        if (ImGui::BeginTable("##ds_table", 3, ImGuiTableFlags_Borders | ImGuiTableFlags_ScrollY, ImVec2(w, 200.0f * style::uiScale))) {
            ImGui::TableSetupColumn("MHz");
            ImGui::TableSetupColumn("TS");
            ImGui::TableSetupColumn("CC / NAC");
            ImGui::TableHeadersRow();
            for (auto& [key, s] : stations) {
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::Text("%.5f", s.freq / 1e6);
                ImGui::TableSetColumnIndex(1);
                if (s.ts) { ImGui::Text("TS%d", s.ts); }
                ImGui::TableSetColumnIndex(2);
                if (!s.dmr) { ImGui::Text("NAC %03X", s.nac); }
                else if (s.cc >= 0) { ImGui::Text("CC%d", s.cc); }
                else { ImGui::TextUnformatted("CC ?"); }
            }
            ImGui::EndTable();
        }
        lck.unlock();

        ImGui::Checkbox("CSV para Excel BR (; e virgula)", &excelBr);
        ImGui::SetNextItemWidth(w);
        if (active) { ImGui::BeginDisabled(); }
        ImGui::InputText("##ds_path", csvPath, sizeof(csvPath));
        if (active) { ImGui::EndDisabled(); }
        if (ImGui::Button("Exportar CSV##ds", ImVec2(w, 0))) { exportCsv(); }
        if (!running && ImGui::Button("Limpar lista##ds", ImVec2(w, 0))) {
            std::lock_guard<std::mutex> l(dataMtx);
            stations.clear();
        }
        saveSettings();
    }

    std::string name;
    bool enabled = true;

    int modeId = 0;
    double startMHz = 144.0;
    double endMHz = 148.0;
    double stepKHz = 12.5;
    int settleMs = 200;
    int dwellMs = 1500;
    float threshold = -70.0f;
    bool excelBr = true;
    char csvPath[1024];

    std::string vfo;
    ModuleManager::Instance* decoder = nullptr;
    std::thread worker;
    std::atomic<bool> running{ false };
    std::atomic<int> cycle{ 0 };
    std::atomic<double> current{ 0 };
    std::atomic<float> level{ 0 };

    std::mutex dataMtx;
    std::map<Key, Station> stations;
    std::map<Key, bool> seenNow;
    std::string status;
    std::string savePath;            // CSV used by the running scan
    std::atomic<bool> newStation{ false };
    std::atomic<bool> unsaved{ false };
    json saved;                      // settings already in the config file
};

MOD_EXPORT void _INIT_() {
    config.setPath(std::string(core::getRoot()) + "/digital_scanner_config.json");
    config.load(json::object());
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new DigitalScannerModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (DigitalScannerModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}

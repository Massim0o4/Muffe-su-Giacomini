#include <SFML/Graphics.hpp>
#include <vector>
#include <cmath>
#include <random>
#include <iostream>
#include <string>
#include <iomanip>
#include <sstream>
#include <functional>
#include <algorithm>
#include <memory>

// ==========================================
// COSTANTI MATEMATICHE ED ENUM
// ==========================================
constexpr float PI = 3.14159265f;
constexpr float PHI = 1.61803398875f; // Sezione Aurea

enum AppState { STATE_MENU, STATE_LOADING, STATE_SIMULATION };
enum PanelView { ALL_PANELS = -1, XY_PLANE = 0, XZ_PLANE = 1, YZ_PLANE = 2, CONTROL_PANEL = 3 };

// ==========================================
// STRUTTURA VETTORE 3D
// ==========================================
struct Vector3f {
    float x{0.0f}, y{0.0f}, z{0.0f};

    Vector3f operator+(const Vector3f& v) const { return {x + v.x, y + v.y, z + v.z}; }
    Vector3f operator-(const Vector3f& v) const { return {x - v.x, y - v.y, z - v.z}; }
    Vector3f operator*(float s) const { return {x * s, y * s, z * s}; }
    Vector3f operator/(float s) const { return {x / s, y / s, z / s}; }

    Vector3f& operator+=(const Vector3f& v) { x += v.x; y += v.y; z += v.z; return *this; }
    Vector3f& operator-=(const Vector3f& v) { x -= v.x; y -= v.y; z -= v.z; return *this; }
    Vector3f& operator*=(float s) { x *= s; y *= s; z *= s; return *this; }

    float lengthSq() const { return x * x + y * y + z * z; }
    float length() const { return std::sqrt(lengthSq()); }

    static float dot(const Vector3f& a, const Vector3f& b) {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }
};

// ==========================================
// PARAMETRI GLOBALI DELLA SIMULAZIONE
// ==========================================
constexpr float Lx = 600.0f;             
constexpr float Ly = 600.0f;
constexpr float Lz = 600.0f;

int N = 80;                              
float d_neighbor = 120.0f;               
float d_separation = 35.0f;              
float s_factor = 0.05f;                  
float a_factor = 0.06f;                  
float c_factor = 0.02f;                  
float V_max = 280.0f;                    

float V_prop = 110.0f;                 // Velocità target di crociera
float k_prop = 0.1f;                  // Guadagno/forza di reazione della spinta
float alpha_angle = 270.0f;              

// ==========================================
// FUNZIONI TOROIDALI
// ==========================================
float toroidalDelta(float k1, float k2, float Lk) {
    float dk = k2 - k1;
    if (dk > Lk / 2.0f) dk -= Lk;
    else if (dk < -Lk / 2.0f) dk += Lk;
    return dk;
}

float toroidalMod(float k, float Lk) {
    return std::fmod(std::fmod(k, Lk) + Lk, Lk);
}

// ==========================================
// STRUTTURA BOID 3D
// ==========================================
struct Boid3D {
    Vector3f position;
    Vector3f velocity;

    Boid3D(float x, float y, float z, float vx, float vy, float vz)
        : position{x, y, z}, velocity{vx, vy, vz} {}

    void update(float dt, const std::vector<Boid3D>& boids) {
        Vector3f v1{0.0f, 0.0f, 0.0f}; // Separazione
        Vector3f v2{0.0f, 0.0f, 0.0f}; // Allineamento
        Vector3f v3{0.0f, 0.0f, 0.0f}; // Coesione
        Vector3f v_cruise{0.0f, 0.0f, 0.0f}; // Forza di Crociera

        Vector3f avg_velocity{0.0f, 0.0f, 0.0f};
        Vector3f center_of_mass{0.0f, 0.0f, 0.0f};

        int neighbor_count = 0;
        int sep_count = 0;

        float rad_half_alpha = (alpha_angle * 0.5f) * (PI / 180.0f);
        float cos_half_alpha = std::cos(rad_half_alpha);
        float v_len = velocity.length();

        for (const auto& other : boids) {
            if (&other == this) continue;

            Vector3f r_toro{
                toroidalDelta(position.x, other.position.x, Lx),
                toroidalDelta(position.y, other.position.y, Ly),
                toroidalDelta(position.z, other.position.z, Lz)
            };

            float d_ij = r_toro.length();

            if (d_ij < d_neighbor && d_ij > 0.0001f) {
                bool in_fov = true;
                if (v_len > 0.0001f) {
                    float cos_theta = Vector3f::dot(velocity, r_toro) / (v_len * d_ij);
                    cos_theta = std::max(-1.0f, std::min(1.0f, cos_theta));

                    if (cos_theta < cos_half_alpha) {
                        in_fov = false;
                    }
                }

                if (in_fov) {
                    if (d_ij < d_separation) {
                        v1 -= r_toro;
                        sep_count++;
                    }
                    avg_velocity += other.velocity;
                    center_of_mass += r_toro;
                    neighbor_count++;
                }
            }
        }

        if (sep_count > 0) v1 *= s_factor;

        if (neighbor_count > 0) {
            avg_velocity = avg_velocity / static_cast<float>(neighbor_count);
            v2 = (avg_velocity - velocity) * a_factor;

            center_of_mass = center_of_mass / static_cast<float>(neighbor_count);
            v3 = center_of_mass * c_factor;
        }

        if (v_len > 0.0001f) {
            Vector3f v_dir = velocity / v_len;
            v_cruise = v_dir * (k_prop * (V_prop - v_len));
        } else {
            v_cruise = Vector3f{1.0f, 0.0f, 0.0f} * (k_prop * V_prop);
        }

        Vector3f v_target = velocity + v1 + v2 + v3 + v_cruise;

        float speed = v_target.length();
        if (speed > V_max) {
            v_target = (v_target / speed) * V_max;
        }

        velocity = v_target;

        position.x = toroidalMod(position.x + velocity.x * dt, Lx);
        position.y = toroidalMod(position.y + velocity.y * dt, Ly);
        position.z = toroidalMod(position.z + velocity.z * dt, Lz);
    }
};

// ==========================================
// METRICHE E RACCOLTA DATI
// ==========================================
struct SimulationMetrics {
    float d_bar{0.0f};
    float sigma_d{0.0f};
    float v_bar{0.0f};
    float sigma_v{0.0f};
};

SimulationMetrics computeMetrics(const std::vector<Boid3D>& boids) {
    SimulationMetrics m;
    int n = static_cast<int>(boids.size());
    if (n < 2) return m;

    float sum_v = 0.0f;
    std::vector<float> speeds(n);
    for (int i = 0; i < n; ++i) {
        speeds[i] = boids[i].velocity.length();
        sum_v += speeds[i];
    }
    m.v_bar = sum_v / n;

    float sum_sq_v = 0.0f;
    for (int i = 0; i < n; ++i) {
        float diff = speeds[i] - m.v_bar;
        sum_sq_v += diff * diff;
    }
    m.sigma_v = std::sqrt(sum_sq_v / n);

    int M = n * (n - 1) / 2;
    std::vector<float> distances;
    distances.reserve(M);

    float sum_d = 0.0f;
    for (int i = 0; i < n - 1; ++i) {
        for (int j = i + 1; j < n; ++j) {
            Vector3f r_toro{
                toroidalDelta(boids[i].position.x, boids[j].position.x, Lx),
                toroidalDelta(boids[i].position.y, boids[j].position.y, Ly),
                toroidalDelta(boids[i].position.z, boids[j].position.z, Lz)
            };
            float dist = r_toro.length();
            distances.push_back(dist);
            sum_d += dist;
        }
    }
    m.d_bar = sum_d / M;

    float sum_sq_d = 0.0f;
    for (float dist : distances) {
        float diff = dist - m.d_bar;
        sum_sq_d += diff * diff;
    }
    m.sigma_d = std::sqrt(sum_sq_d / M);

    return m;
}

struct RecordedData {
    std::vector<float> allDistances;
    std::vector<float> allSpeeds;
    float elapsedTime{0.0f};

    void clear() {
        allDistances.clear();
        allSpeeds.clear();
        elapsedTime = 0.0f;
    }

    void recordFrame(const std::vector<Boid3D>& boids, float dt) {
        elapsedTime += dt;
        int n = static_cast<int>(boids.size());
        for (int i = 0; i < n; ++i) {
            allSpeeds.push_back(boids[i].velocity.length());
            for (int j = i + 1; j < n; ++j) {
                Vector3f r_toro{
                    toroidalDelta(boids[i].position.x, boids[j].position.x, Lx),
                    toroidalDelta(boids[i].position.y, boids[j].position.y, Ly),
                    toroidalDelta(boids[i].position.z, boids[j].position.z, Lz)
                };
                allDistances.push_back(r_toro.length());
            }
        }
    }
};

// ==========================================
// RENDERING DINAMICO ISTOGRAMMI
// ==========================================
void renderHistograms(sf::RenderWindow& histoWindow, const RecordedData& data, bool isRecording, const sf::Font& font) {
    constexpr int NUM_BINS = 20;

    auto computeHistogram = [](const std::vector<float>& data, int numBins, float minVal, float maxVal) {
        std::vector<int> bins(numBins, 0);
        if (data.empty() || maxVal <= minVal) return bins;

        float binWidth = (maxVal - minVal) / numBins;
        for (float val : data) {
            int idx = static_cast<int>((val - minVal) / binWidth);
            if (idx < 0) idx = 0;
            if (idx >= numBins) idx = numBins - 1;
            bins[idx]++;
        }
        return bins;
    };

    float maxDist = (std::sqrt(Lx*Lx + Ly*Ly + Lz*Lz) / 2.0f);
    std::vector<int> distBins = computeHistogram(data.allDistances, NUM_BINS, 0.0f, maxDist);
    int maxDistCount = distBins.empty() ? 1 : *std::max_element(distBins.begin(), distBins.end());

    std::vector<int> speedBins = computeHistogram(data.allSpeeds, NUM_BINS, 0.0f, V_max * 1.1f);
    int maxSpeedCount = speedBins.empty() ? 1 : *std::max_element(speedBins.begin(), speedBins.end());

    histoWindow.clear(sf::Color(20, 20, 30));

    auto drawSingleHisto = [&](float startX, float startY, float width, float height, 
                               const std::vector<int>& bins, int maxCount, 
                               float maxValX, const std::string& title, sf::Color barColor) {
        
        sf::RectangleShape bg(sf::Vector2f(width, height));
        bg.setPosition(startX, startY);
        bg.setFillColor(sf::Color(30, 30, 45));
        bg.setOutlineThickness(1.0f);
        bg.setOutlineColor(sf::Color(80, 80, 110));
        histoWindow.draw(bg);

        sf::Text titleText(title, font, 14);
        titleText.setFillColor(sf::Color::White);
        titleText.setStyle(sf::Text::Bold);
        titleText.setPosition(startX + 10.0f, startY - 25.0f);
        histoWindow.draw(titleText);

        if (bins.empty() || maxCount == 0) {
            sf::Text noData("In attesa di dati (Premere REC)...", font, 12);
            noData.setFillColor(sf::Color(200, 100, 100));
            noData.setPosition(startX + width/4.0f, startY + height/2.0f);
            histoWindow.draw(noData);
            return;
        }

        float binW = width / NUM_BINS;

        for (int i = 0; i < NUM_BINS; ++i) {
            float barH = (static_cast<float>(bins[i]) / maxCount) * (height - 30.0f);
            
            sf::RectangleShape bar(sf::Vector2f(binW - 2.0f, barH));
            bar.setPosition(startX + i * binW + 1.0f, startY + height - barH);
            bar.setFillColor(barColor);
            histoWindow.draw(bar);
        }

        sf::Text minLabel("0", font, 10);
        minLabel.setFillColor(sf::Color(180, 180, 200));
        minLabel.setPosition(startX, startY + height + 5.0f);
        histoWindow.draw(minLabel);

        std::ostringstream ssMax;
        ssMax << std::fixed << std::setprecision(0) << maxValX;
        sf::Text maxLabel(ssMax.str(), font, 10);
        maxLabel.setFillColor(sf::Color(180, 180, 200));
        maxLabel.setPosition(startX + width - 25.0f, startY + height + 5.0f);
        histoWindow.draw(maxLabel);
    };

    drawSingleHisto(50.0f, 50.0f, 370.0f, 300.0f, distBins, maxDistCount, maxDist, 
                    "Distribuzione Distanze (d_ij)", sf::Color(100, 200, 255));

    drawSingleHisto(480.0f, 50.0f, 370.0f, 300.0f, speedBins, maxSpeedCount, V_max, 
                    "Distribuzione Velocita (v_i)", sf::Color(120, 255, 120));

    std::ostringstream ssTime;
    ssTime << "Tempo di Registrazione: " << std::fixed << std::setprecision(1) << data.elapsedTime << " s";
    if (isRecording) {
        ssTime << "  (In corso...)";
    } else if (data.elapsedTime > 0.0f) {
        ssTime << "  (Completato)";
    }

    sf::Text timeText(ssTime.str(), font, 14);
    timeText.setFillColor(isRecording ? sf::Color(255, 120, 120) : sf::Color(220, 220, 220));
    timeText.setStyle(sf::Text::Bold);
    
    float textX = (900.0f - timeText.getLocalBounds().width) / 2.0f;
    timeText.setPosition(textX, 395.0f);
    histoWindow.draw(timeText);

    histoWindow.display();
}

// ==========================================
// STRUTTURA BOTTONI INTERATTIVI
// ==========================================
struct Button {
    sf::FloatRect rect;
    std::string label;
    std::function<void()> onClick;
};

// ==========================================
// MAIN
// ==========================================
int main() {
    constexpr unsigned int BASE_PANEL_W = 400;
    constexpr unsigned int BASE_PANEL_H = 400;
    constexpr unsigned int WIN_W = BASE_PANEL_W * 2;
    constexpr unsigned int WIN_H = BASE_PANEL_H * 2;

    sf::RenderWindow window(sf::VideoMode(WIN_W, WIN_H), "Boids 3D - Simulazione e Parametri");
    window.setFramerateLimit(60);

    std::unique_ptr<sf::RenderWindow> histoWindow = nullptr;

    AppState currentState = STATE_MENU;
    bool isPaused = false; 
    bool isRecording = false;
    RecordedData recordedData;

    PanelView activeView = ALL_PANELS; 

    sf::Clock clickClock;
    float doubleClickThreshold = 0.3f;

    std::mt19937 rng(42);
    std::uniform_real_distribution<float> dist_x(0.0f, Lx);
    std::uniform_real_distribution<float> dist_y(0.0f, Ly);
    std::uniform_real_distribution<float> dist_z(0.0f, Lz);
    std::uniform_real_distribution<float> dist_v(-1.0f, 1.0f);

    std::vector<Boid3D> boids;
    
    auto reinitBoids = [&](int targetN) {
        boids.clear();
        boids.reserve(targetN);
        std::uniform_real_distribution<float> dist_speed(V_prop * 0.5f, V_prop * 1.5f);

        for (int i = 0; i < targetN; ++i) {
            Vector3f dir{dist_v(rng), dist_v(rng), dist_v(rng)};
            float len = dir.length();
            float speed = dist_speed(rng);

            if (len < 0.0001f) dir = Vector3f{1.0f, 0.0f, 0.0f} * speed;
            else dir = (dir / len) * speed;
            
            boids.emplace_back(dist_x(rng), dist_y(rng), dist_z(rng),
                               dir.x, dir.y, dir.z);
        }
    };

    sf::Font font;
    bool fontLoaded = font.loadFromFile("/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf");
    if (!fontLoaded) fontLoaded = font.loadFromFile("/usr/share/fonts/TTF/DejaVuSans.ttf");

    sf::Text text;
    if (fontLoaded) {
        text.setFont(font);
        text.setCharacterSize(12);
        text.setFillColor(sf::Color::White);
    }

    sf::ConvexShape arrowShape;
    arrowShape.setPointCount(3);

    std::vector<Button> menuButtons;
    std::vector<Button> simButtons;

    sf::Clock clock;
    sf::Clock loadingClock;
    float loadingDuration = 3.0f; // Durata del caricamento in secondi
    float goldenTheta = 0.0f;     // Angolo polare per la spirale aurea

    while (window.isOpen()) {
        // 1. GESTIONE EVENTI
        sf::Event event;
        while (window.pollEvent(event)) {
            if (event.type == sf::Event::Closed) {
                if (histoWindow) histoWindow->close();
                window.close();
            }
            else if (event.type == sf::Event::KeyPressed) {
                if (currentState == STATE_SIMULATION) {
                    if (event.key.code == sf::Keyboard::Space) {
                        isPaused = !isPaused;
                    }
                    else if (event.key.code == sf::Keyboard::Escape) {
                        activeView = ALL_PANELS; 
                    }
                }
            }
            else if (event.type == sf::Event::MouseButtonPressed && event.mouseButton.button == sf::Mouse::Left) {
                sf::Vector2f mousePos(static_cast<float>(event.mouseButton.x), static_cast<float>(event.mouseButton.y));

                if (currentState == STATE_MENU) {
                    for (const auto& btn : menuButtons) {
                        if (btn.rect.contains(mousePos)) {
                            btn.onClick();
                        }
                    }
                } 
                else if (currentState == STATE_SIMULATION) {
                    bool isDoubleClick = (clickClock.restart().asSeconds() < doubleClickThreshold);

                    if (isDoubleClick) {
                        if (activeView != ALL_PANELS) {
                            activeView = ALL_PANELS;
                        } else {
                            if (mousePos.x < BASE_PANEL_W && mousePos.y < BASE_PANEL_H) activeView = XY_PLANE;
                            else if (mousePos.x >= BASE_PANEL_W && mousePos.y < BASE_PANEL_H) activeView = XZ_PLANE;
                            else if (mousePos.x < BASE_PANEL_W && mousePos.y >= BASE_PANEL_H) activeView = YZ_PLANE;
                            else activeView = CONTROL_PANEL;
                        }
                    } else {
                        for (const auto& btn : simButtons) {
                            if (btn.rect.contains(mousePos)) {
                                btn.onClick();
                            }
                        }
                    }
                }
            }
        }

        // 2. EVENTI FINESTRA ISTOGRAMMI
        if (histoWindow && histoWindow->isOpen()) {
            sf::Event hEvent;
            while (histoWindow->pollEvent(hEvent)) {
                if (hEvent.type == sf::Event::Closed || 
                   (hEvent.type == sf::Event::KeyPressed && hEvent.key.code == sf::Keyboard::Escape)) {
                    histoWindow->close();
                    histoWindow.reset();
                    break;
                }
            }
        }

        float dt = clock.restart().asSeconds();
        if (dt > 0.1f) dt = 0.1f;

        // ==========================================
        // STATO 1: MENU INIZIALE DI SELEZIONE
        // ==========================================
        if (currentState == STATE_MENU) {
            window.clear(sf::Color(15, 15, 25));

            sf::RectangleShape menuBg(sf::Vector2f(500.0f, 600.0f));
            menuBg.setPosition(150.0f, 100.0f);
            menuBg.setFillColor(sf::Color(25, 25, 40));
            menuBg.setOutlineThickness(2.0f);
            menuBg.setOutlineColor(sf::Color(80, 80, 120));
            window.draw(menuBg);

            menuButtons.clear();
            float startY = 200.0f;
            float lineSpacing = 30.0f;
            float btnX = 520.0f;

            auto addMenuPair = [&](int lineIndex, std::function<void()> onMinus, std::function<void()> onPlus) {
                float y = startY + (lineIndex * lineSpacing);
                menuButtons.push_back({sf::FloatRect(btnX, y, 30, 20), "-", onMinus});
                menuButtons.push_back({sf::FloatRect(btnX + 35, y, 30, 20), "+", onPlus});
            };

            addMenuPair(0, [&]() { N = std::max(10, N - 10); }, [&]() { N = std::min(250, N + 10); });
            addMenuPair(1, [&]() { d_neighbor = std::max(10.0f, d_neighbor - 10.0f); }, [&]() { d_neighbor += 10.0f; });
            addMenuPair(2, [&]() { d_separation = std::max(5.0f, d_separation - 5.0f); }, [&]() { d_separation += 5.0f; });
            addMenuPair(3, [&]() { s_factor = std::max(0.005f, s_factor - 0.005f); }, [&]() { s_factor += 0.005f; });
            addMenuPair(4, [&]() { a_factor = std::max(0.005f, a_factor - 0.005f); }, [&]() { a_factor += 0.005f; });
            addMenuPair(5, [&]() { c_factor = std::max(0.002f, c_factor - 0.002f); }, [&]() { c_factor += 0.002f; });
            addMenuPair(6, [&]() { V_max = std::max(50.0f, V_max - 20.0f); }, [&]() { V_max += 20.0f; });
            addMenuPair(7, [&]() { V_prop = std::max(20.0f, V_prop - 10.0f); }, [&]() { V_prop += 10.0f; });

            menuButtons.push_back({sf::FloatRect(250.0f, 580.0f, 300.0f, 45.0f), "[ AVVIA SIMULAZIONE ]", [&]() {
                reinitBoids(N);
                loadingClock.restart();
                goldenTheta = 0.0f;
                currentState = STATE_LOADING;
            }});

            if (fontLoaded) {
                sf::Text titleText("CONFIGURAZIONE INIZIALE BOIDS 3D", font, 18);
                titleText.setStyle(sf::Text::Bold);
                titleText.setFillColor(sf::Color(100, 200, 255));
                titleText.setPosition(200.0f, 130.0f);
                window.draw(titleText);

                std::ostringstream ss;
                ss << " Numero Boids (N)     : " << N << "\n\n"
                   << " Dist. Vicinato (d)   : " << std::fixed << std::setprecision(1) << d_neighbor << "\n\n"
                   << " Dist. Separazione    : " << d_separation << "\n\n"
                   << " Fattore Separazione  : " << std::setprecision(3) << s_factor << "\n\n"
                   << " Fattore Allineamento : " << a_factor << "\n\n"
                   << " Fattore Coesione     : " << c_factor << "\n\n"
                   << " Velocita Max (V_max) : " << std::setprecision(1) << V_max << "\n\n"
                   << " Vel. Crociera (V_p)  : " << V_prop << "\n\n";

                text.setString(ss.str());
                text.setCharacterSize(13);
                text.setPosition(180.0f, startY);
                window.draw(text);

                for (const auto& btn : menuButtons) {
                    sf::RectangleShape btnShape(sf::Vector2f(btn.rect.width, btn.rect.height));
                    btnShape.setPosition(btn.rect.left, btn.rect.top);
                    btnShape.setFillColor(btn.label.find("AVVIA") != std::string::npos ? sf::Color(40, 140, 60) : sf::Color(50, 50, 80));
                    btnShape.setOutlineThickness(1.0f);
                    btnShape.setOutlineColor(sf::Color(140, 140, 180));
                    window.draw(btnShape);

                    sf::Text btnText(btn.label, font, btn.label.find("AVVIA") != std::string::npos ? 14 : 12);
                    btnText.setFillColor(sf::Color::White);
                    btnText.setStyle(sf::Text::Bold);
                    float textX = btn.rect.left + (btn.rect.width - btnText.getLocalBounds().width) / 2.0f;
                    float textY = btn.rect.top + (btn.rect.height - btnText.getLocalBounds().height) / 2.0f - 2.0f;
                    btnText.setPosition(textX, textY);
                    window.draw(btnText);
                }
            }
            window.display();
        }
        // ==========================================
        // STATO 2: SCHERMATA DI CARICAMENTO (SPIRALE AUREA)
        // ==========================================
        else if (currentState == STATE_LOADING) {
            window.clear(sf::Color(15, 15, 25));

            float centerX = WIN_W / 2.0f;
            float centerY = WIN_H / 2.0f;

            // Raggio iniziale visibile (es. 40px) per evitare che il boid giri su sé stesso al centro
            float initialRadius = 40.0f;
            
            // Accrescimento del raggio basato sulla sezione aurea
            float growthFactor = 20.0f;
            float r = initialRadius + growthFactor * std::pow(PHI, goldenTheta / PI);

            float bx = centerX + r * std::cos(goldenTheta);
            float by = centerY + r * std::sin(goldenTheta);

            // Calcolo dell'angolo del vettore velocità lungo la spirale (dr/dtheta e r)
            float dr_dtheta = (growthFactor / PI) * std::log(PHI) * std::pow(PHI, goldenTheta / PI);
            
            // Componenti della velocità cartesiana: vx = dr*cos - r*sin, vy = dr*sin + r*cos
            float vx = dr_dtheta * std::cos(goldenTheta) - r * std::sin(goldenTheta);
            float vy = dr_dtheta * std::sin(goldenTheta) + r * std::cos(goldenTheta);
            
            float heading = std::atan2(vy, vx);

            // Disegno del Boid BIANCO
            arrowShape.setPoint(0, sf::Vector2f(16.0f, 0.0f));
            arrowShape.setPoint(1, sf::Vector2f(-10.0f, -7.0f));
            arrowShape.setPoint(2, sf::Vector2f(-10.0f, 7.0f));
            arrowShape.setFillColor(sf::Color::White); // Boid BIANCO
            arrowShape.setPosition(bx, by);
            arrowShape.setRotation(heading * (180.0f / PI));
            window.draw(arrowShape);

            goldenTheta += 0.04f;

            if (fontLoaded) {
                sf::Text loadText("Inizializzazione Vettori e Simulazione in corso...", font, 14);
                loadText.setFillColor(sf::Color(180, 180, 200));
                loadText.setPosition(centerX - 210.0f, centerY + 250.0f);
                window.draw(loadText);
            }

            window.display();

            if (loadingClock.getElapsedTime().asSeconds() >= loadingDuration) {
                currentState = STATE_SIMULATION;
            }
        }
        // ==========================================
        // STATO 3: ESECUZIONE SIMULAZIONE
        // ==========================================
        else if (currentState == STATE_SIMULATION) {
            if (!isPaused) {
                std::vector<Boid3D> boids_copy = boids;
                for (auto& boid : boids) {
                    boid.update(dt, boids_copy);
                }

                if (isRecording) {
                    recordedData.recordFrame(boids, dt);
                }
            }

            SimulationMetrics metrics = computeMetrics(boids);
            window.clear(sf::Color(15, 15, 25));

            auto drawProjection = [&](float offsetX, float offsetY, float panelW, float panelH, int axisX, int axisY, sf::Color baseColor, const std::string& planeTitle, const std::string& labelX, const std::string& labelY) {
                sf::RectangleShape panelBg(sf::Vector2f(panelW - 4, panelH - 4));
                panelBg.setPosition(offsetX + 2, offsetY + 2);
                panelBg.setFillColor(sf::Color(25, 25, 40));
                panelBg.setOutlineThickness(1.0f);
                panelBg.setOutlineColor(sf::Color(80, 80, 100));
                window.draw(panelBg);

                int numDivisions = 4; 
                float marginL = 45.0f; 
                float marginT = 30.0f;
                float usableW = panelW - marginL - 20.0f;
                float usableH = panelH - marginT - 45.0f; 

                float scale = (activeView == ALL_PANELS) ? 1.0f : 1.8f;
                arrowShape.setPoint(0, sf::Vector2f(8.0f * scale, 0.0f));
                arrowShape.setPoint(1, sf::Vector2f(-5.0f * scale, -3.5f * scale));
                arrowShape.setPoint(2, sf::Vector2f(-5.0f * scale, 3.5f * scale));

                for (int i = 0; i <= numDivisions; ++i) {
                    float norm = static_cast<float>(i) / numDivisions;
                    float valX = norm * Lx;          
                    float valY = norm * Ly;          

                    float gx = offsetX + marginL + norm * usableW;
                    sf::Vertex vertLine[] = {
                        sf::Vertex(sf::Vector2f(gx, offsetY + marginT), sf::Color(50, 50, 75)),
                        sf::Vertex(sf::Vector2f(gx, offsetY + marginT + usableH), sf::Color(50, 50, 75))
                    };
                    window.draw(vertLine, 2, sf::Lines);

                    float gy = offsetY + marginT + (1.0f - norm) * usableH; 
                    sf::Vertex horizLine[] = {
                        sf::Vertex(sf::Vector2f(offsetX + marginL, gy), sf::Color(50, 50, 75)),
                        sf::Vertex(sf::Vector2f(offsetX + marginL + usableW, gy), sf::Color(50, 50, 75))
                    };
                    window.draw(horizLine, 2, sf::Lines);

                    if (fontLoaded) {
                        sf::Text coordText;
                        coordText.setFont(font);
                        coordText.setCharacterSize(10);
                        coordText.setFillColor(sf::Color(180, 180, 200));

                        coordText.setString(std::to_string(static_cast<int>(valX)));
                        coordText.setPosition(gx - 8.0f, offsetY + marginT + usableH + 4.0f);
                        window.draw(coordText);

                        coordText.setString(std::to_string(static_cast<int>(valY)));
                        coordText.setPosition(offsetX + 10.0f, gy - 6.0f);
                        window.draw(coordText);
                    }
                }

                if (fontLoaded) {
                    sf::Text axisLabel;
                    axisLabel.setFont(font);
                    axisLabel.setCharacterSize(12);
                    axisLabel.setFillColor(sf::Color::White);
                    axisLabel.setStyle(sf::Text::Bold);

                    axisLabel.setString("Asse " + labelX);
                    axisLabel.setPosition(offsetX + marginL + usableW / 2.0f - 22.0f, offsetY + marginT + usableH + 20.0f);
                    window.draw(axisLabel);

                    axisLabel.setString("Asse " + labelY);
                    axisLabel.setPosition(offsetX + 5.0f, offsetY + 6.0f);
                    window.draw(axisLabel);
                }

                arrowShape.setFillColor(baseColor);
                for (const auto& boid : boids) {
                    float px = (axisX == 0) ? boid.position.x : ((axisX == 1) ? boid.position.y : boid.position.z);
                    float py = (axisY == 0) ? boid.position.x : ((axisY == 1) ? boid.position.y : boid.position.z);
                    float vx = (axisX == 0) ? boid.velocity.x : ((axisX == 1) ? boid.velocity.y : boid.velocity.z);
                    float vy = (axisY == 0) ? boid.velocity.x : ((axisY == 1) ? boid.velocity.y : boid.velocity.z);

                    float screenX = offsetX + marginL + (px / Lx) * usableW;
                    float screenY = offsetY + marginT + (1.0f - (py / Ly)) * usableH;
                    
                    float angle_deg = std::atan2(-vy, vx) * (180.0f / PI);

                    arrowShape.setPosition(screenX, screenY);
                    arrowShape.setRotation(angle_deg);
                    window.draw(arrowShape);
                }

                if (fontLoaded) {
                    sf::RectangleShape labelBg(sf::Vector2f(100.0f, 20.0f));
                    labelBg.setPosition(offsetX + panelW - 108.0f, offsetY + 6.0f);
                    labelBg.setFillColor(sf::Color(10, 10, 20, 220));
                    labelBg.setOutlineThickness(1.0f);
                    labelBg.setOutlineColor(baseColor);
                    window.draw(labelBg);

                    sf::Text titleText;
                    titleText.setFont(font);
                    titleText.setString(planeTitle);
                    titleText.setCharacterSize(12);
                    titleText.setFillColor(baseColor);
                    titleText.setStyle(sf::Text::Bold);
                    titleText.setPosition(offsetX + panelW - 102.0f, offsetY + 7.0f);
                    window.draw(titleText);
                }
            };

            auto drawControlPanel = [&](float offsetX, float offsetY, float panelW, float panelH) {
                sf::RectangleShape infoBg(sf::Vector2f(panelW - 4, panelH - 4));
                infoBg.setPosition(offsetX + 2, offsetY + 2);
                infoBg.setFillColor(sf::Color(20, 20, 30));
                infoBg.setOutlineThickness(1.0f);
                infoBg.setOutlineColor(sf::Color(100, 100, 120));
                window.draw(infoBg);

                float startTextX = offsetX + 15.0f;
                float startTextY = offsetY + 15.0f;
                float btnX = offsetX + panelW - 65.0f; 
                float lineSpacing = 18.0f;

                simButtons.clear();
                auto addButtonPair = [&](int lineIndex, std::function<void()> onMinus, std::function<void()> onPlus) {
                    float y = startTextY + (lineIndex * lineSpacing) + 2.0f;
                    simButtons.push_back({sf::FloatRect(btnX, y, 22, 15), "-", onMinus});
                    simButtons.push_back({sf::FloatRect(btnX + 26, y, 22, 15), "+", onPlus});
                };

                addButtonPair(2, [&]() { if (N > 10) { N -= 10; reinitBoids(N); } }, [&]() { if (N < 250) { N += 10; reinitBoids(N); } });
                addButtonPair(3, [&]() { d_neighbor = std::max(10.0f, d_neighbor - 10.0f); }, [&]() { d_neighbor += 10.0f; });
                addButtonPair(4, [&]() { d_separation = std::max(5.0f, d_separation - 5.0f); }, [&]() { d_separation += 5.0f; });
                addButtonPair(5, [&]() { s_factor = std::max(0.005f, s_factor - 0.005f); }, [&]() { s_factor += 0.005f; });
                addButtonPair(6, [&]() { a_factor = std::max(0.005f, a_factor - 0.005f); }, [&]() { a_factor += 0.005f; });
                addButtonPair(7, [&]() { c_factor = std::max(0.002f, c_factor - 0.002f); }, [&]() { c_factor += 0.002f; });
                addButtonPair(8, [&]() { V_max = std::max(50.0f, V_max - 20.0f); }, [&]() { V_max += 20.0f; });
                addButtonPair(9, [&]() { V_prop = std::max(20.0f, V_prop - 10.0f); }, [&]() { V_prop += 10.0f; });
                addButtonPair(10, [&]() { alpha_angle = std::max(30.0f, alpha_angle - 15.0f); }, [&]() { alpha_angle = std::min(360.0f, alpha_angle + 15.0f); });

                float bottomBtnY = offsetY + panelH - 35.0f;
                simButtons.push_back({sf::FloatRect(startTextX, bottomBtnY, 150, 24), 
                    isRecording ? "[ REC ON ]" : "[ REC START ]", 
                    [&]() { 
                        isRecording = !isRecording; 
                        if (isRecording) recordedData.clear(); 
                    }
                });

                simButtons.push_back({sf::FloatRect(startTextX + 165.0f, bottomBtnY, 150, 24), 
                    histoWindow ? "[ HIDE GRAPH ]" : "[ SHOW RESULTS ]", 
                    [&]() { 
                        if (histoWindow) {
                            histoWindow->close();
                            histoWindow.reset();
                        } else {
                            histoWindow = std::make_unique<sf::RenderWindow>(sf::VideoMode(900, 450), "Istogrammi di Distribuzione Boids (Live)");
                            histoWindow->setFramerateLimit(30);
                        }
                    }
                });

                if (fontLoaded) {
                    std::ostringstream ss;
                    ss << "=== CONTROLLO PARAMETRI (INTERATTIVO) ===\n\n"
                       << " N (Boids)       : " << N << "\n"
                       << " d (Vicinato)    : " << std::fixed << std::setprecision(1) << d_neighbor << "\n"
                       << " d_s (Separaz.)  : " << d_separation << "\n"
                       << " s (Fatt. Sep)   : " << std::setprecision(3) << s_factor << "\n"
                       << " a (Fatt. Allin) : " << a_factor << "\n"
                       << " c (Fatt. Coes)  : " << c_factor << "\n"
                       << " V_max           : " << std::setprecision(1) << V_max << "\n"
                       << " V_cruise        : " << V_prop << "\n"
                       << " Alpha (Visione) : " << alpha_angle << " deg\n\n"
                       << "=== STATISTICHE IN OUTPUT ===\n"
                       << " d_bar = " << std::setprecision(2) << metrics.d_bar << " | sig_d = " << metrics.sigma_d << "\n"
                       << " v_bar = " << metrics.v_bar << " | sig_v = " << metrics.sigma_v << "\n\n"
                       << " [SPAZIO: Pausa]  [ESC / DblClick: Zoom]";

                    text.setString(ss.str());
                    text.setPosition(startTextX, startTextY);
                    window.draw(text);

                    for (const auto& btn : simButtons) {
                        sf::RectangleShape btnShape(sf::Vector2f(btn.rect.width, btn.rect.height));
                        btnShape.setPosition(btn.rect.left, btn.rect.top);
                        
                        if (btn.label.find("REC ON") != std::string::npos) {
                            btnShape.setFillColor(sf::Color(180, 40, 40));
                        } else if (btn.label.find("HIDE GRAPH") != std::string::npos) {
                            btnShape.setFillColor(sf::Color(40, 140, 60));
                        } else {
                            btnShape.setFillColor(sf::Color(50, 50, 80));
                        }

                        btnShape.setOutlineThickness(1.0f);
                        btnShape.setOutlineColor(sf::Color(140, 140, 180));
                        window.draw(btnShape);

                        sf::Text btnText;
                        btnText.setFont(font);
                        btnText.setString(btn.label);
                        btnText.setCharacterSize(11);
                        btnText.setFillColor(sf::Color::White);
                        
                        float textX = btn.rect.left + (btn.rect.width - btnText.getLocalBounds().width) / 2.0f - 1.0f;
                        float textY = btn.rect.top + (btn.rect.height - btnText.getLocalBounds().height) / 2.0f - 2.0f;
                        btnText.setPosition(textX, textY);
                        
                        window.draw(btnText);
                    }
                }
            };

            if (activeView == ALL_PANELS) {
                drawProjection(0, 0, BASE_PANEL_W, BASE_PANEL_H, 0, 1, sf::Color(100, 200, 255), "Piano XY", "X", "Y");
                drawProjection(BASE_PANEL_W, 0, BASE_PANEL_W, BASE_PANEL_H, 0, 2, sf::Color(255, 180, 100), "Piano XZ", "X", "Z");
                drawProjection(0, BASE_PANEL_H, BASE_PANEL_W, BASE_PANEL_H, 1, 2, sf::Color(120, 255, 120), "Piano YZ", "Y", "Z");
                drawControlPanel(BASE_PANEL_W, BASE_PANEL_H, BASE_PANEL_W, BASE_PANEL_H);
            } 
            else if (activeView == XY_PLANE) {
                drawProjection(0, 0, WIN_W, WIN_H, 0, 1, sf::Color(100, 200, 255), "Piano XY [SCHERMO INTERO]", "X", "Y");
            } 
            else if (activeView == XZ_PLANE) {
                drawProjection(0, 0, WIN_W, WIN_H, 0, 2, sf::Color(255, 180, 100), "Piano XZ [SCHERMO INTERO]", "X", "Z");
            } 
            else if (activeView == YZ_PLANE) {
                drawProjection(0, 0, WIN_W, WIN_H, 1, 2, sf::Color(120, 255, 120), "Piano YZ [SCHERMO INTERO]", "X", "Z");
            } 
            else if (activeView == CONTROL_PANEL) {
                drawControlPanel(0, 0, WIN_W, WIN_H);
            }

            if (isPaused && fontLoaded) {
                sf::RectangleShape pauseBanner(sf::Vector2f(160.0f, 30.0f));
                pauseBanner.setPosition(WIN_W / 2.0f - 80.0f, 10.0f);
                pauseBanner.setFillColor(sf::Color(200, 40, 40, 230));
                pauseBanner.setOutlineThickness(2.0f);
                pauseBanner.setOutlineColor(sf::Color::White);
                window.draw(pauseBanner);

                sf::Text pauseText("PAUSA (SPAZIO)", font, 13);
                pauseText.setFillColor(sf::Color::White);
                pauseText.setStyle(sf::Text::Bold);
                pauseText.setPosition(WIN_W / 2.0f - 60.0f, 16.0f);
                window.draw(pauseText);
            }

            window.display();

            if (histoWindow && histoWindow->isOpen()) {
                renderHistograms(*histoWindow, recordedData, isRecording, font);
            }
        }
    }

    return 0;
}
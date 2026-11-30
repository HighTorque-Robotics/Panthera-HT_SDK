#include "example_com_options.hpp"
#include "MigrationSupport.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
using namespace migration;
struct Plot {
    std::string path;
    std::vector<std::array<double, 13>> rows;
    void save() {
        if (rows.empty())
            return;
        std::filesystem::path csv = path;
        csv.replace_extension(".csv");
        if (std::filesystem::exists(path) || std::filesystem::exists(csv))
            throw std::runtime_error("Output exists; choose --output another.svg");
        std::ofstream data(csv);
        data << std::setprecision(17)
             << "t,q1,q2,q3,q4,q5,q6,actual1,actual2,actual3,actual4,actual5,actual6\n";
        for (auto &row : rows) {
            for (int i = 0; i < 13; i++)
                data << (i ? "," : "") << row[i];
            data << '\n';
        }
        std::ofstream svg(path);
        svg << "<svg xmlns='http://www.w3.org/2000/svg' width='1100' height='900'><rect width='1100' "
               "height='900' fill='white'/><text x='25' y='25'>Joint tracking (rad): blue desired, orange "
               "actual</text>";
        for (int j = 0; j < 6; j++) {
            double low = 1e9, high = -1e9, error = 0;
            for (auto &r : rows) {
                low = std::min({low, r[j + 1], r[j + 7]});
                high = std::max({high, r[j + 1], r[j + 7]});
                error += std::pow(r[j + 1] - r[j + 7], 2);
            }
            low -= .05;
            high += .05;
            double x = 30 + (j % 2) * 550, y = 65 + (j / 2) * 280, span = std::max(.001, rows.back()[0]);
            svg << "<text x='" << x << "' y='" << y - 12 << "'>Joint " << j + 1 << "; RMSE "
                << std::sqrt(error / rows.size()) << " rad; " << low << ".." << high << "</text><rect x='"
                << x << "' y='" << y << "' width='480' height='210' fill='none' stroke='#aaa'/>";
            for (int offset : {1, 7}) {
                svg << "<polyline fill='none' stroke='" << (offset == 1 ? "#1769aa" : "#ed7d31")
                    << "' points='";
                for (auto &r : rows)
                    svg << x + 480 * r[0] / span << ',' << y + 210 * (high - r[j + offset]) / (high - low)
                        << ' ';
                svg << "'/>";
            }
            svg << "<text x='" << x << "' y='" << y + 230 << "'>0 .. " << span << " s</text>";
            std::cout << "Joint " << j + 1 << " RMSE " << std::sqrt(error / rows.size()) << '\n';
        }
        svg << "</svg>";
        if (!svg || !data)
            throw std::runtime_error("Cannot write plot");
        std::cout << "Plot: " << path << '\n';
    }
};
int main(int argc, char **argv) {
    if (!panthera_example::arguments(argc, argv)) return 2;
    return run(argc, argv, [](Context &c) {
        Vec center = {-.3, 1.1, 1.1, .2, -.3, 0}, amplitude = {.4, .4, .4, .5, .4, 0}, low, high;
        c.robot->getJointLimits(low, high);
        Vec demoLow={-M_PI,0,0,0,-M_PI/2,-M_PI},demoHigh={M_PI,M_PI,M_PI,M_PI/2,M_PI/2,M_PI};
        for(int i=0;i<6;i++){low[i]=std::max(low[i],demoLow[i]);high[i]=std::min(high[i],demoHigh[i]);}
        for (int i = 0; i < 6; i++)
            amplitude[i] =
                std::max(0., std::min(amplitude[i], .8 * std::min(center[i] - low[i], high[i] - center[i])));
        Plot plot{c.output};
        try {
            c.move(Vec(6, 0));
            c.move(center);
            double start = c.now(), next = start;
            while (c.now() - start < 20) {
                c.check();
                double t = c.now() - start;
                auto actual = c.q(), g = c.robot->getGravity(actual);
                Vec desired(6), v(6);
                std::array<double, 13> row;
                row[0] = t;
                double limits[] = {21, 36, 36, 21, 10, 10};
                for (int i = 0; i < 6; i++) {
                    desired[i] = center[i] + amplitude[i] * std::sin(M_PI * t);
                    v[i] = amplitude[i] * M_PI * std::cos(M_PI * t);
                    g[i] = std::clamp(g[i], -limits[i], limits[i]);
                    row[i + 1] = desired[i];
                    row[i + 7] = actual[i];
                }
                c.mit(desired, v, g);
                plot.rows.push_back(row);
                next += .002;
                c.wait(std::max(0., next - c.now()));
            }
            c.move(center);
            c.move(Vec(6, 0));
        } catch (...) {
            plot.save();
            throw;
        }
        plot.save();
    });
}

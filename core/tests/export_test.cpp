#include <gtest/gtest.h>

#include <cmath>

#include <set>
#include <string>

#include "chitri/export.hpp"

namespace {

class ExportTest : public ::testing::Test {
protected:
    static void SetUpTestSuite()
    {
        // cheap pogo pulls some cables under the tiles, so holes and connectors show up too
        chitri::params p;
        p.wPogo = 0.1;
        s_ = new chitri::solution{chitri::solve(p)};
        j_ = new nlohmann::json(chitri::result_json(*s_, p));
    }
    static void TearDownTestSuite()
    {
        delete j_;
        delete s_;
    }
    static const chitri::solution& s() { return *s_; }
    static const nlohmann::json& j() { return *j_; }

private:
    static chitri::solution* s_;
    static nlohmann::json* j_;
};

chitri::solution* ExportTest::s_ = nullptr;
nlohmann::json* ExportTest::j_ = nullptr;

TEST_F(ExportTest, HasEveryTopLevelKey)
{
    for (const char* key : {"version", "params", "faces", "field", "lanes", "holes", "hingeSlots", "pogoPairs", "pogoConnectors",
                            "components", "nets", "verification", "stats"})
        EXPECT_TRUE(j().contains(key)) << key;
    EXPECT_EQ(j()["version"], 1);
    EXPECT_EQ(j()["params"]["L"], 60.0);
}

TEST_F(ExportTest, FacesCarryPoseAndHinge)
{
    ASSERT_EQ(j()["faces"].size(), 4u);
    EXPECT_TRUE(j()["faces"][0]["hinge"].is_null());
    for (int f = 1; f < 4; ++f) {
        const auto& h = j()["faces"][f]["hinge"];
        ASSERT_TRUE(h.is_object());
        EXPECT_NEAR(h["foldAngle"].get<double>(), s().b.net.faces[f].fold_angle, 1e-12);
    }
    const auto& r = j()["faces"][1]["rotation"];
    EXPECT_NEAR(r[0][1].get<double>(), s().b.net.faces[1].rotation(0, 1), 1e-12);
}

TEST_F(ExportTest, FacesNameTheirParent)
{
    EXPECT_EQ(j()["faces"][0]["parent"], -1);
    for (int f = 1; f < 4; ++f) EXPECT_EQ(j()["faces"][f]["parent"], 0);
}

TEST_F(ExportTest, CountsMatchTheSolution)
{
    EXPECT_EQ(j()["holes"].size(), s().b.holes.size());
    EXPECT_TRUE(j()["field"].empty());
    EXPECT_TRUE(j()["lanes"].empty());
    EXPECT_TRUE(j()["hingeSlots"].empty());
    EXPECT_EQ(j()["pogoPairs"].size(), s().b.pogos.size());
    EXPECT_EQ(j()["pogoConnectors"].size(), s().b.connectors.size());
    for (const auto& c : j()["pogoConnectors"]) {
        EXPECT_EQ(c["pairs"].size(), c["pins"].get<std::size_t>());
        EXPECT_EQ(c["pinNets"].size(), c["pins"].get<std::size_t>());
        EXPECT_GT(c["standoff"].get<double>(), 0.0);
        for (const auto& id : c["pairs"]) {
            const auto& q = j()["pogoPairs"][id.get<std::size_t>()];
            EXPECT_EQ(q["connector"], c["id"]);
            EXPECT_EQ(q["base3d"].size(), 3u);
            EXPECT_GT(q["riser"].get<double>(), 0.0);
        }
    }
    EXPECT_EQ(j()["components"].size(), 13u);
    ASSERT_EQ(j()["nets"].size(), 2u);
    for (int n = 0; n < 2; ++n) EXPECT_EQ(j()["nets"][n]["segments"].size(), s().routes.nets[n].edges.size());
}

TEST_F(ExportTest, UsedHolesNamedByNet)
{
    std::set<std::string> nets;
    int used = 0;
    for (const auto& h : j()["holes"])
        if (!h["net"].is_null()) {
            ++used;
            nets.insert(h["net"].get<std::string>());
        }
    EXPECT_GT(used, 0);
    EXPECT_EQ(nets, (std::set<std::string>{"PWR", "GND"}));
}

// Threading steps cover each net's cables once, solder point to solder point, starting at the battery.
TEST_F(ExportTest, ThreadingCoversEveryCableFromTheBattery)
{
    ASSERT_EQ(j()["threading"].size(), 2u);
    for (std::size_t n = 0; n < 2; ++n) {
        const auto& t = j()["threading"][n];
        EXPECT_EQ(t["net"], j()["nets"][n]["name"]);
        ASSERT_FALSE(t["cables"].empty());
        EXPECT_EQ(t["cables"][0]["steps"][0]["label"].get<std::string>().rfind("BT1", 0), 0u);
        std::size_t moves = 0;
        double length = 0;
        for (const auto& c : t["cables"]) {
            EXPECT_EQ(c["steps"].front()["action"], "solder");
            EXPECT_EQ(c["steps"].back()["action"], "solder");
            moves += c["steps"].size() - 2;
            length += c["length"].get<double>();
            for (const auto& st : c["steps"]) {
                EXPECT_FALSE(st["label"].get<std::string>().empty());
                EXPECT_TRUE(st["at"]["face"].is_number_integer());
            }
        }
        // pogo contacts join cables; no cable goes through one
        std::size_t contacts = 0;
        for (const auto& seg : j()["nets"][n]["segments"]) contacts += seg["kind"] == "pogo" ? 1 : 0;
        EXPECT_EQ(moves + contacts, j()["nets"][n]["segments"].size());
        EXPECT_NEAR(length, j()["nets"][n]["length"].get<double>(), 1e-9);
    }
}

// A cable may lie over a hole it does not go through; only holes it goes through are drilled.
TEST_F(ExportTest, ThroughHolesMatchThroughSegments)
{
    const auto& out = j();
    int segments = 0;
    for (const auto& n : out["nets"])
        for (const auto& seg : n["segments"]) segments += seg["kind"] == "through" ? 1 : 0;
    ASSERT_GT(segments, 0);
    int through = 0;
    for (const auto& h : out["holes"]) {
        ASSERT_TRUE(h["through"].is_boolean());
        if (!h["through"].get<bool>()) continue;
        ++through;
        EXPECT_FALSE(h["net"].is_null());
    }
    EXPECT_EQ(through, segments);
}

TEST_F(ExportTest, VerificationAndStatsCopied)
{
    EXPECT_EQ(j()["verification"]["ok"], s().check.ok);
    EXPECT_EQ(j()["stats"]["iterations"], s().routes.iterations);
}

TEST_F(ExportTest, SegmentSidesOnRunsAndPads)
{
    for (const auto& n : j()["nets"]) {
        for (const auto& seg : n["segments"]) {
            const std::string kind = seg["kind"];
            EXPECT_EQ(seg["side"].is_null(), kind == "through" || kind == "pogo") << kind;
        }
        EXPECT_GT(n["length"].get<double>(), 0.0);
    }
}

TEST_F(ExportTest, HolePathsListEveryUsedHoleInStitchOrder)
{
    for (const auto& n : j()["nets"]) {
        const std::string name = n["name"];
        std::set<int> listed;
        ASSERT_FALSE(n["holePaths"].empty()) << name;
        for (const auto& path : n["holePaths"]) {
            ASSERT_FALSE(path.empty());
            for (std::size_t k = 0; k < path.size(); ++k) {
                const int h = path[k];
                listed.insert(h);
                // neighbours in a path are one straight run apart on one face
                if (k == 0) continue;
                const auto& a = j()["holes"][path[k - 1].get<int>()];
                const auto& b = j()["holes"][h];
                if (a["face"] != b["face"]) continue;
                const double dx = a["pos"][0].get<double>() - b["pos"][0].get<double>();
                const double dy = a["pos"][1].get<double>() - b["pos"][1].get<double>();
                EXPECT_LE(std::hypot(dx, dy), chitri::params{}.maxRun + 1e-9);
            }
        }
        std::set<int> used;
        for (const auto& h : j()["holes"])
            if (h["net"] == name) used.insert(h["id"].get<int>());
        EXPECT_EQ(listed, used) << name;
    }
}

}  // namespace

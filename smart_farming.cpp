// Smart Farming 3D Simulator (C++ + OpenGL + FreeGLUT, MinGW / Windows)
// Compile: g++ smart_farming.cpp -o smart_farming -lfreeglut -lopengl32 -lglu32
//
// FEATURES
//   1. 105 Agricultural Crops across 7 categories (Rice in #1 position)
//   2. 6 Interactive Crop Plots (#1-#6) with moisture-reactive soil & 4 growth stages
//   3. 6 Botanical 3D Plant Archetypes (Grain, Tall Stalk, Bush, Bloom, Root, Vine)
//   4. 7 Clickable 3D Structures (Farmhouse, Barn & Silo, Pond & Pump,
//      Water Tower, Windmill, Catmull-Rom Spline Tractor, Dual Sprinklers)
//   5. Dynamic Weather (Sunny, Cloudy, Rainy) with fog, clouds, rain & wind speed
//   6. Procedural OpenGL Textures & 3D Raycast Picking via gluUnProject
//   7. Interactive OpenGL Left Control Deck + Plain-Text Save (data/farm-state.dat)
//
// KEYBOARD
//   Space      Pause / Resume crop growth
//   I          Toggle Sprinklers (irrigation)
//   T          Start / Pause Tractor
//   W          Cycle Weather (Sunny / Cloudy / Rainy)
//   R          Reset Camera to Overview
//   1 - 6      Select Plot #1 - #6
//   Esc        Close Guide (or exit)
//
// MOUSE
//   Left-drag (3D view)    Orbit camera
//   Right-drag (3D view)   Pan camera
//   Wheel (3D view / UI)   Zoom 3D view / Scroll panel & crop list
//   Left-click (3D view)   Select / Inspect Plot or Farm Structure

#ifdef _WIN32
  #ifndef WIN32_LEAN_AND_MEAN
    #define WIN32_LEAN_AND_MEAN
  #endif
  #ifndef NOMINMAX
    #define NOMINMAX
  #endif
  #include <windows.h>
  #include <direct.h>
  #include <GL/freeglut.h>
  #include <GL/glu.h>
#elif defined(__APPLE__)
  #include <sys/stat.h>
  #include <GLUT/glut.h>
  #include <OpenGL/glu.h>
#else
  #include <sys/stat.h>
  #include <GL/freeglut.h>
  #include <GL/glu.h>
#endif

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <deque>
#include <fstream>
#include <functional>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace farm {

// ============================================================================
// 1. Math & Geometry Helpers
// ============================================================================

static const float kPi = 3.14159265359f;

struct Vec3 {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;

  Vec3() {}
  Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}

  Vec3 operator+(const Vec3& o) const { return Vec3(x + o.x, y + o.y, z + o.z); }
  Vec3 operator-(const Vec3& o) const { return Vec3(x - o.x, y - o.y, z - o.z); }
  Vec3 operator*(float s) const { return Vec3(x * s, y * s, z * s); }
  Vec3 operator/(float s) const { return Vec3(x / s, y / s, z / s); }

  float lengthSq() const { return x * x + y * y + z * z; }
  float length() const { return std::sqrt(lengthSq()); }

  Vec3 normalized() const {
    float len = length();
    if (len < 1e-6f) return Vec3(0.0f, 0.0f, 0.0f);
    return *this / len;
  }
};

struct ColorRGB {
  float r = 1.0f;
  float g = 1.0f;
  float b = 1.0f;
};

inline int clampi(int v, int lo, int hi) {
  return std::max(lo, std::min(hi, v));
}

inline float clampf(float v, float lo, float hi) {
  return std::max(lo, std::min(hi, v));
}

inline float lerpf(float a, float b, float t) {
  return a + (b - a) * t;
}

inline float dampf(float current, float target, float lambda, float dt) {
  return lerpf(current, target, 1.0f - std::exp(-lambda * dt));
}

inline ColorRGB lerpColor(const ColorRGB& a, const ColorRGB& b, float t) {
  ColorRGB out;
  out.r = lerpf(a.r, b.r, t);
  out.g = lerpf(a.g, b.g, t);
  out.b = lerpf(a.b, b.b, t);
  return out;
}

inline ColorRGB hexToRgb(unsigned int hex) {
  ColorRGB out;
  out.r = static_cast<float>((hex >> 16) & 0xFF) / 255.0f;
  out.g = static_cast<float>((hex >> 8) & 0xFF) / 255.0f;
  out.b = static_cast<float>(hex & 0xFF) / 255.0f;
  return out;
}

inline Vec3 catmullRomClosed(const std::vector<Vec3>& pts, float t) {
  if (pts.empty()) return Vec3();
  int n = static_cast<int>(pts.size());
  float wrapped = t - std::floor(t);
  float scaled = wrapped * static_cast<float>(n);
  int idx = static_cast<int>(std::floor(scaled)) % n;
  float u = scaled - std::floor(scaled);

  const Vec3& p0 = pts[(idx - 1 + n) % n];
  const Vec3& p1 = pts[idx % n];
  const Vec3& p2 = pts[(idx + 1) % n];
  const Vec3& p3 = pts[(idx + 2) % n];

  float u2 = u * u;
  float u3 = u2 * u;

  return Vec3(
      0.5f * ((2.0f * p1.x) + (-p0.x + p2.x) * u +
              (2.0f * p0.x - 5.0f * p1.x + 4.0f * p2.x - p3.x) * u2 +
              (-p0.x + 3.0f * p1.x - 3.0f * p2.x + p3.x) * u3),
      0.5f * ((2.0f * p1.y) + (-p0.y + p2.y) * u +
              (2.0f * p0.y - 5.0f * p1.y + 4.0f * p2.y - p3.y) * u2 +
              (-p0.y + 3.0f * p1.y - 3.0f * p2.y + p3.y) * u3),
      0.5f * ((2.0f * p1.z) + (-p0.z + p2.z) * u +
              (2.0f * p0.z - 5.0f * p1.z + 4.0f * p2.z - p3.z) * u2 +
              (-p0.z + 3.0f * p1.z - 3.0f * p2.z + p3.z) * u3));
}

struct AABB {
  Vec3 min;
  Vec3 max;
};

inline bool intersectRayAxis(float o, float d, float bMin, float bMax, float& tMin, float& tMax) {
  if (std::fabs(d) < 1e-6f) {
    return o >= bMin && o <= bMax;
  }
  float invD = 1.0f / d;
  float t1 = (bMin - o) * invD;
  float t2 = (bMax - o) * invD;
  if (t1 > t2) std::swap(t1, t2);
  tMin = std::max(tMin, t1);
  tMax = std::min(tMax, t2);
  return tMin <= tMax;
}

inline bool intersectRayAABB(const Vec3& origin, const Vec3& dir, const AABB& box, float& tHit) {
  float tMin = 0.0f;
  float tMax = 1e9f;
  if (!intersectRayAxis(origin.x, dir.x, box.min.x, box.max.x, tMin, tMax)) return false;
  if (!intersectRayAxis(origin.y, dir.y, box.min.y, box.max.y, tMin, tMax)) return false;
  if (!intersectRayAxis(origin.z, dir.z, box.min.z, box.max.z, tMin, tMax)) return false;
  tHit = tMin;
  return true;
}

// ============================================================================
// 2. Crop Catalog (105 Varieties - Rice First)
// ============================================================================

enum class CropCategory {
  All = 0,
  Grains,
  Vegetables,
  Fruits,
  Legumes,
  CashCrops,
  HerbsSpices,
  Forage
};

enum class CropArchetype {
  Grain = 0,
  Tall,
  Bush,
  Bloom,
  Root,
  Vine
};

struct CropInfo {
  std::string id;
  std::string label;
  CropCategory category;
  CropArchetype archetype;
  int yieldKg;
  float growthRatePerSec;
  int idealMoisture;
  unsigned int accentHex;
  std::string description;
};

const std::vector<CropInfo>& getAllCrops() {
  static const std::vector<CropInfo> kCrops = {
      // Grains & Cereals (15) - Rice in first place
      {"rice", "Rice", CropCategory::Grains, CropArchetype::Grain, 58, 3.8f, 82, 0xfde047,
       "Aromatic paddy rice grain thriving in high soil moisture."},
      {"wheat", "Golden Wheat", CropCategory::Grains, CropArchetype::Grain, 42, 4.8f, 55, 0xeab308,
       "Fast-growing cereal grain turning golden at maturity."},
      {"corn", "Sweet Corn", CropCategory::Grains, CropArchetype::Tall, 65, 3.6f, 65, 0xf59e0b,
       "Tall maize stalks producing golden cobs and tassels."},
      {"barley", "Pearl Barley", CropCategory::Grains, CropArchetype::Grain, 44, 4.6f, 52, 0xd97706,
       "Hardy cereal crop with bearded golden spikelets."},
      {"oats", "Rolled Oats", CropCategory::Grains, CropArchetype::Grain, 40, 4.7f, 56, 0xca8a04,
       "Cool-season grain forming drooping panicle clusters."},
      {"millet", "Finger Millet", CropCategory::Grains, CropArchetype::Grain, 36, 4.9f, 44, 0xa16207,
       "Drought-tolerant cereal grain suited to warm plots."},
      {"sorghum", "Red Sorghum", CropCategory::Grains, CropArchetype::Tall, 52, 4.0f, 46, 0xb45309,
       "Heat-hardy tall cereal topped with dense crimson grain heads."},
      {"rye", "Winter Rye", CropCategory::Grains, CropArchetype::Grain, 39, 4.5f, 50, 0xa3e635,
       "Deep-rooted winter cereal prized for soil resilience."},
      {"buckwheat", "Buckwheat", CropCategory::Grains, CropArchetype::Bloom, 34, 5.2f, 52, 0xfef08a,
       "Quick-maturing pseudocereal topped with pale blossom clusters."},
      {"quinoa", "Andean Quinoa", CropCategory::Grains, CropArchetype::Grain, 32, 4.2f, 48, 0xf43f5e,
       "High-protein grain producing vibrant ruby seed plumes."},
      {"spelt", "Ancient Spelt", CropCategory::Grains, CropArchetype::Grain, 41, 4.1f, 54, 0xeab308,
       "Heritage hulled wheat variety with tall slender stems."},
      {"teff", "Ivory Teff", CropCategory::Grains, CropArchetype::Grain, 29, 4.8f, 48, 0xfde68a,
       "Fine-seeded cereal grass adapted to sunny conditions."},
      {"amaranth", "Crimson Amaranth", CropCategory::Grains, CropArchetype::Tall, 37, 4.4f, 50, 0xe11d48,
       "Showy broad-leafed grain bearing deep crimson plumes."},
      {"triticale", "Triticale", CropCategory::Grains, CropArchetype::Grain, 45, 4.3f, 55, 0x84cc16,
       "Hybrid wheat-rye cereal combining vigor and grain yield."},
      {"popcorn", "Flint Popcorn", CropCategory::Grains, CropArchetype::Tall, 48, 3.7f, 60, 0xfbbf24,
       "Hard-kernel maize cultivar bred for crisp popping ears."},

      // Vegetables (30)
      {"tomato", "Vine Tomato", CropCategory::Vegetables, CropArchetype::Bush, 54, 4.1f, 70, 0xef4444,
       "Bushy green vines bearing ripe red fruit clusters."},
      {"potato", "Russet Potato", CropCategory::Vegetables, CropArchetype::Root, 82, 3.8f, 66, 0xa16207,
       "Starchy tuber crop grown beneath dense leafy hills."},
      {"sweet_potato", "Sweet Potato", CropCategory::Vegetables, CropArchetype::Root, 76, 3.7f, 62, 0xea580c,
       "Spreading root crop yielding nutrient-rich orange tubers."},
      {"carrot", "Nantes Carrot", CropCategory::Vegetables, CropArchetype::Root, 62, 4.3f, 64, 0xf97316,
       "Crisp orange taproots crowned with feathery green tops."},
      {"onion", "Red Onion", CropCategory::Vegetables, CropArchetype::Root, 58, 4.0f, 60, 0xbe185d,
       "Pungent layered bulbs topped with tubular green shoots."},
      {"garlic", "Hardneck Garlic", CropCategory::Vegetables, CropArchetype::Root, 35, 3.9f, 56, 0xe2e8f0,
       "Aromatic segmented bulbs cultivated in well-drained furrows."},
      {"bell_pepper", "Bell Pepper", CropCategory::Vegetables, CropArchetype::Bush, 48, 3.9f, 68, 0xef4444,
       "Compact pepper bushes producing sweet glossy crimson pods."},
      {"lettuce", "Crisp Lettuce", CropCategory::Vegetables, CropArchetype::Root, 44, 5.4f, 72, 0x84cc16,
       "Fast-harvest leafy rosettes requiring steady surface moisture."},
      {"spinach", "Baby Spinach", CropCategory::Vegetables, CropArchetype::Root, 36, 5.5f, 70, 0x22c55e,
       "Tender dark-green leaf crop thriving in mild weather."},
      {"kale", "Curly Kale", CropCategory::Vegetables, CropArchetype::Root, 42, 4.7f, 65, 0x15803d,
       "Hardy brassica with ruffled mineral-rich green leaves."},
      {"broccoli", "Broccoli Crown", CropCategory::Vegetables, CropArchetype::Root, 46, 4.0f, 68, 0x16a34a,
       "Sturdy brassica forming tight emerald floret heads."},
      {"cauliflower", "Cauliflower", CropCategory::Vegetables, CropArchetype::Root, 52, 3.8f, 70, 0xf1f5f9,
       "Broad-leafed cultivar shielding compact white curds."},
      {"cabbage", "Green Cabbage", CropCategory::Vegetables, CropArchetype::Root, 74, 3.9f, 68, 0x4ade80,
       "Dense layered leafy heads suited to cool irrigated beds."},
      {"zucchini", "Zucchini", CropCategory::Vegetables, CropArchetype::Vine, 68, 4.6f, 68, 0x16a34a,
       "Productive summer squash yielding tender green fruits."},
      {"cucumber", "Garden Cucumber", CropCategory::Vegetables, CropArchetype::Vine, 64, 4.5f, 72, 0x22c55e,
       "Trailing vine crop producing crisp hydrated green fruits."},
      {"eggplant", "Purple Eggplant", CropCategory::Vegetables, CropArchetype::Bush, 56, 3.7f, 66, 0x7e22ce,
       "Warm-season nightshade bearing glossy violet fruits."},
      {"okra", "Green Okra", CropCategory::Vegetables, CropArchetype::Bush, 40, 4.3f, 54, 0x65a30d,
       "Sun-loving stalks producing tender ribbed green pods."},
      {"green_pea", "Sugar Snap Pea", CropCategory::Vegetables, CropArchetype::Vine, 38, 4.8f, 64, 0x4ade80,
       "Nitrogen-fixing vines loaded with sweet crisp pods."},
      {"snap_bean", "French Snap Bean", CropCategory::Vegetables, CropArchetype::Bush, 42, 4.9f, 62, 0x22c55e,
       "Bush legume yielding slender tender green pods."},
      {"radish", "Cherry Radish", CropCategory::Vegetables, CropArchetype::Root, 34, 5.6f, 64, 0xe11d48,
       "Ultra-fast root vegetable forming bright crimson globes."},
      {"beetroot", "Ruby Beetroot", CropCategory::Vegetables, CropArchetype::Root, 55, 4.2f, 62, 0x9f1239,
       "Earthy deep-magenta roots topped with veined greens."},
      {"turnip", "Purple Turnip", CropCategory::Vegetables, CropArchetype::Root, 50, 4.4f, 62, 0xa855f7,
       "Crisp bi-color root crop adapted to moderate moisture."},
      {"celery", "Crisp Celery", CropCategory::Vegetables, CropArchetype::Root, 49, 3.6f, 78, 0x84cc16,
       "Moisture-loving stalks grown in rich hydrated furrows."},
      {"asparagus", "Spear Asparagus", CropCategory::Vegetables, CropArchetype::Grain, 33, 3.5f, 60, 0x16a34a,
       "Perennial shoots emerging as upright emerald spears."},
      {"pumpkin", "Sugar Pumpkin", CropCategory::Vegetables, CropArchetype::Vine, 92, 3.2f, 64, 0xea580c,
       "Sprawling vines ripening heavy sweet orange pumpkins."},
      {"butternut", "Butternut Squash", CropCategory::Vegetables, CropArchetype::Vine, 84, 3.4f, 62, 0xf59e0b,
       "Golden-tan winter squash prized for long storage life."},
      {"leek", "Sweet Leek", CropCategory::Vegetables, CropArchetype::Root, 46, 3.8f, 66, 0xa3e635,
       "Mild allium stalks blanched in deep loamy soil."},
      {"artichoke", "Globe Artichoke", CropCategory::Vegetables, CropArchetype::Bloom, 41, 3.3f, 60, 0x65a30d,
       "Sculptural silver-green plants bearing edible flower buds."},
      {"brussels", "Brussels Sprout", CropCategory::Vegetables, CropArchetype::Tall, 45, 3.5f, 66, 0x22c55e,
       "Sturdy stalks studded with miniature green cabbage buds."},
      {"parsnip", "Cream Parsnip", CropCategory::Vegetables, CropArchetype::Root, 52, 3.6f, 60, 0xfef3c7,
       "Sweet ivory taproots developing rich flavor in cool soil."},

      // Fruits & Berries (18)
      {"strawberry", "Strawberry", CropCategory::Fruits, CropArchetype::Vine, 42, 4.5f, 72, 0xef4444,
       "Low-growing runners bearing fragrant ruby berries."},
      {"blueberry", "Highbush Blueberry", CropCategory::Fruits, CropArchetype::Bush, 36, 3.4f, 70, 0x3b82f6,
       "Woody berry shrubs covered in indigo fruit clusters."},
      {"raspberry", "Red Raspberry", CropCategory::Fruits, CropArchetype::Bush, 34, 3.8f, 68, 0xe11d48,
       "Branched canes producing bright tart crimson berries."},
      {"blackberry", "Thornless Blackberry", CropCategory::Fruits, CropArchetype::Bush, 38, 3.7f, 66, 0x4c1d95,
       "Vigorous berry bushes heavy with deep violet fruit."},
      {"watermelon", "Crimson Watermelon", CropCategory::Fruits, CropArchetype::Vine, 105, 3.3f, 68, 0x15803d,
       "Sun-drenched vines swelling large striped sweet melons."},
      {"cantaloupe", "Cantaloupe Melon", CropCategory::Fruits, CropArchetype::Vine, 78, 3.6f, 64, 0xfb923c,
       "Netted aromatic melons ripening under warm sunlight."},
      {"honeydew", "Honeydew Melon", CropCategory::Fruits, CropArchetype::Vine, 82, 3.5f, 64, 0xbef264,
       "Smooth pale-green melons prized for sweet juicy flesh."},
      {"pineapple", "Gold Pineapple", CropCategory::Fruits, CropArchetype::Root, 68, 2.8f, 56, 0xeab308,
       "Spiky rosette crowns forming sweet golden tropical fruit."},
      {"banana", "Dwarf Banana", CropCategory::Fruits, CropArchetype::Tall, 88, 3.1f, 76, 0xfacc15,
       "Broad-leafed tropical stalks yielding golden fruit hands."},
      {"papaya", "Sun Papaya", CropCategory::Fruits, CropArchetype::Tall, 76, 3.3f, 70, 0xf97316,
       "Fast-fruiting tropical trunks laden with amber melons."},
      {"mango", "Dwarf Mango", CropCategory::Fruits, CropArchetype::Bush, 72, 2.7f, 62, 0xf59e0b,
       "Compact orchard canopy producing sweet golden-orange fruit."},
      {"pomegranate", "Pomegranate", CropCategory::Fruits, CropArchetype::Bush, 58, 3.0f, 48, 0xdc2626,
       "Drought-resilient shrubs bearing jewel-red orchard fruit."},
      {"passionfruit", "Passionfruit", CropCategory::Fruits, CropArchetype::Vine, 40, 3.6f, 68, 0x7e22ce,
       "Lush trailing vines bearing aromatic purple fruits."},
      {"grapevine", "Concord Grape", CropCategory::Fruits, CropArchetype::Vine, 64, 3.4f, 58, 0x6d28d9,
       "Trellised vines producing clusters of deep purple grapes."},
      {"kiwi", "Golden Kiwi", CropCategory::Fruits, CropArchetype::Vine, 52, 3.2f, 68, 0xa16207,
       "Vigorous fruiting vines yielding tangy vitamin-rich fruit."},
      {"cranberry", "Bog Cranberry", CropCategory::Fruits, CropArchetype::Vine, 35, 3.8f, 84, 0xbe123c,
       "Trailing groundcover berries thriving in saturated soil."},
      {"dragonfruit", "Dragonfruit", CropCategory::Fruits, CropArchetype::Tall, 56, 3.1f, 46, 0xec4899,
       "Cactus-vine columns bearing vibrant magenta scales."},
      {"fig", "Black Mission Fig", CropCategory::Fruits, CropArchetype::Bush, 48, 3.0f, 52, 0x581c87,
       "Broad-leafed fruiting shrubs yielding honeyed dark figs."},

      // Legumes & Pulses (12)
      {"soybean", "Golden Soybean", CropCategory::Legumes, CropArchetype::Bush, 46, 4.3f, 62, 0x84cc16,
       "Protein-rich legume bushes covered in fuzzy seed pods."},
      {"chickpea", "Desi Chickpea", CropCategory::Legumes, CropArchetype::Bush, 38, 4.4f, 46, 0xeab308,
       "Feathery pulse crop thriving in drier sunny soil."},
      {"red_lentil", "Red Lentil", CropCategory::Legumes, CropArchetype::Bush, 34, 4.6f, 48, 0xf97316,
       "Compact nitrogen-fixing pulse yielding split coral seeds."},
      {"green_gram", "Mung Bean", CropCategory::Legumes, CropArchetype::Bush, 32, 4.8f, 54, 0x22c55e,
       "Quick-maturing tropical pulse with slender green pods."},
      {"black_gram", "Urad Dal", CropCategory::Legumes, CropArchetype::Bush, 31, 4.6f, 54, 0x475569,
       "Dense bushy legume enriching soil nitrogen naturally."},
      {"kidney_bean", "Red Kidney Bean", CropCategory::Legumes, CropArchetype::Bush, 40, 4.2f, 60, 0xb91c1c,
       "Upright bean bushes producing glossy crimson seeds."},
      {"pinto_bean", "Pinto Bean", CropCategory::Legumes, CropArchetype::Bush, 42, 4.3f, 58, 0xd97706,
       "Hardy dry-bean cultivar yielding speckled tan pods."},
      {"black_bean", "Black Turtle Bean", CropCategory::Legumes, CropArchetype::Bush, 39, 4.3f, 60, 0x334155,
       "Compact pulse plants prized for dense dark protein beans."},
      {"pigeon_pea", "Pigeon Pea", CropCategory::Legumes, CropArchetype::Tall, 44, 3.8f, 48, 0xeab308,
       "Deep-rooted perennial shrub legume resisting dry spells."},
      {"groundnut", "Virginia Peanut", CropCategory::Legumes, CropArchetype::Root, 48, 4.0f, 52, 0xca8a04,
       "Low legume foliage maturing edible pods underground."},
      {"broad_bean", "Fava Broad Bean", CropCategory::Legumes, CropArchetype::Tall, 45, 4.1f, 62, 0x4ade80,
       "Sturdy upright stalks lined with plump green bean pods."},
      {"cowpea", "Black-Eyed Pea", CropCategory::Legumes, CropArchetype::Vine, 36, 4.5f, 48, 0xfef08a,
       "Heat-tolerant vining pulse thriving in sandy loam."},

      // Cash Crops & Oilseeds (12)
      {"sunflower", "Sunflower", CropCategory::CashCrops, CropArchetype::Bloom, 38, 4.3f, 50, 0xfacc15,
       "Broad-leafed heliotrope with bright golden blooms."},
      {"canola", "Yellow Canola", CropCategory::CashCrops, CropArchetype::Bloom, 42, 4.4f, 56, 0xfde047,
       "Bright yellow oilseed blossoms producing high-oil seeds."},
      {"sesame", "White Sesame", CropCategory::CashCrops, CropArchetype::Tall, 28, 4.2f, 44, 0xfef3c7,
       "Heat-hardy oilseed stalks lined with ivory seed capsules."},
      {"flaxseed", "Blue Flaxseed", CropCategory::CashCrops, CropArchetype::Bloom, 30, 4.5f, 52, 0x60a5fa,
       "Slender fiber and oilseed stems crowned with sky-blue blooms."},
      {"safflower", "Orange Safflower", CropCategory::CashCrops, CropArchetype::Bloom, 34, 4.1f, 42, 0xfb923c,
       "Deep-taproot thistle-like oilseed with fiery orange florets."},
      {"castor", "Castor Bean", CropCategory::CashCrops, CropArchetype::Tall, 44, 3.7f, 48, 0xdc2626,
       "Bold star-leafed industrial oilseed with crimson seed spikes."},
      {"mustard", "Brown Mustard", CropCategory::CashCrops, CropArchetype::Bloom, 35, 4.7f, 52, 0xeab308,
       "Fast brassica oilseed blanketing plots in yellow blossoms."},
      {"cotton", "Upland Cotton", CropCategory::CashCrops, CropArchetype::Bush, 48, 3.5f, 56, 0xf8fafc,
       "Warm-climate fiber shrubs opening fluffy white cotton bolls."},
      {"sugarcane", "Sweet Sugarcane", CropCategory::CashCrops, CropArchetype::Tall, 110, 2.9f, 76, 0x84cc16,
       "Towering jointed canes storing sucrose-rich sap."},
      {"sugar_beet", "Sugar Beet", CropCategory::CashCrops, CropArchetype::Root, 86, 3.6f, 64, 0xe2e8f0,
       "Broad leafy tops powering large pale sucrose taproots."},
      {"hemp", "Fiber Hemp", CropCategory::CashCrops, CropArchetype::Tall, 62, 4.2f, 56, 0x16a34a,
       "Rapid-growing bast fiber crop with dense serrated canopies."},
      {"jute", "Golden Jute", CropCategory::CashCrops, CropArchetype::Tall, 58, 4.0f, 78, 0xa3e635,
       "Long-stemmed natural fiber crop thriving in humid soil."},

      // Herbs & Spices (14)
      {"basil", "Sweet Basil", CropCategory::HerbsSpices, CropArchetype::Bush, 24, 5.2f, 64, 0x22c55e,
       "Fragrant tender herb bushes thriving in warm sunny plots."},
      {"mint", "Garden Spearmint", CropCategory::HerbsSpices, CropArchetype::Root, 26, 5.3f, 72, 0x4ade80,
       "Vigorous aromatic groundcover herb loving moist soil."},
      {"cilantro", "Fresh Cilantro", CropCategory::HerbsSpices, CropArchetype::Root, 22, 5.4f, 62, 0x16a34a,
       "Delicate culinary greens grown for leaves and coriander seed."},
      {"rosemary", "Rosemary", CropCategory::HerbsSpices, CropArchetype::Bush, 25, 4.0f, 42, 0x059669,
       "Woody Mediterranean needle-leaf herb preferring dry warmth."},
      {"thyme", "Lemon Thyme", CropCategory::HerbsSpices, CropArchetype::Root, 21, 4.6f, 44, 0x65a30d,
       "Low fragrant thyme mats tolerant of sunny dry spells."},
      {"oregano", "Greek Oregano", CropCategory::HerbsSpices, CropArchetype::Root, 23, 4.8f, 46, 0x22c55e,
       "Hardy culinary herb packed with essential aromatic oils."},
      {"lavender", "English Lavender", CropCategory::HerbsSpices, CropArchetype::Bloom, 27, 3.9f, 40, 0xa855f7,
       "Fragrant silver-green shrubs sending up violet flower spikes."},
      {"chamomile", "Roman Chamomile", CropCategory::HerbsSpices, CropArchetype::Bloom, 24, 4.9f, 52, 0xfef08a,
       "Delicate daisy-like herbal blooms brewed for calming tea."},
      {"turmeric", "Golden Turmeric", CropCategory::HerbsSpices, CropArchetype::Root, 42, 3.4f, 72, 0xf59e0b,
       "Lush broad-leafed spice plants growing bright orange rhizomes."},
      {"ginger", "Spice Ginger", CropCategory::HerbsSpices, CropArchetype::Root, 44, 3.3f, 74, 0xd97706,
       "Aromatic reed-like stems cultivating pungent root rhizomes."},
      {"chili", "Cayenne Chili", CropCategory::HerbsSpices, CropArchetype::Bush, 36, 4.2f, 60, 0xdc2626,
       "Fiery pepper bushes loaded with slender scarlet pods."},
      {"fenugreek", "Fenugreek", CropCategory::HerbsSpices, CropArchetype::Root, 28, 5.0f, 54, 0x84cc16,
       "Quick-growing aromatic leaf and spice seed herb."},
      {"lemongrass", "Lemongrass", CropCategory::HerbsSpices, CropArchetype::Grain, 34, 4.3f, 66, 0xbef264,
       "Clumping citrus-scented grass stalks prized in culinary use."},
      {"saffron", "Saffron Crocus", CropCategory::HerbsSpices, CropArchetype::Bloom, 20, 3.6f, 46, 0xc084fc,
       "Delicate violet crocus blossoms yielding prized crimson stigmas."},

      // Forage & Cover Crops (4)
      {"alfalfa", "Purple Alfalfa", CropCategory::Forage, CropArchetype::Bloom, 66, 4.5f, 58, 0xa855f7,
       "Deep-rooted nitrogen-fixing forage with violet clover blooms."},
      {"clover", "Crimson Clover", CropCategory::Forage, CropArchetype::Bloom, 54, 4.8f, 60, 0xe11d48,
       "Pollinator-friendly cover crop topped with crimson blossoms."},
      {"ryegrass", "Perennial Ryegrass", CropCategory::Forage, CropArchetype::Grain, 60, 5.0f, 64, 0x22c55e,
       "Lush pasture grass protecting topsoil against erosion."},
      {"sudangrass", "Sorghum Sudangrass", CropCategory::Forage, CropArchetype::Tall, 72, 4.6f, 54, 0x65a30d,
       "Fast biomass cover grass building rich organic matter."},
  };
  return kCrops;
}

const std::unordered_map<std::string, int>& buildCropIndexMap() {
  static const std::unordered_map<std::string, int> kIndexMap = []() {
    std::unordered_map<std::string, int> m;
    const auto& crops = getAllCrops();
    for (int i = 0; i < static_cast<int>(crops.size()); ++i) {
      m.insert(std::make_pair(crops[i].id, i));
    }
    return m;
  }();
  return kIndexMap;
}

int findCropIndexById(const std::string& id) {
  const auto& m = buildCropIndexMap();
  auto it = m.find(id);
  return it != m.end() ? it->second : -1;
}

const CropInfo* findCropById(const std::string& id) {
  int idx = findCropIndexById(id);
  if (idx < 0) return nullptr;
  return &getAllCrops()[idx];
}

const char* cropCategoryName(CropCategory cat) {
  switch (cat) {
    case CropCategory::All: return "All";
    case CropCategory::Grains: return "Grains";
    case CropCategory::Vegetables: return "Vegetables";
    case CropCategory::Fruits: return "Fruits";
    case CropCategory::Legumes: return "Legumes";
    case CropCategory::CashCrops: return "Cash Crops";
    case CropCategory::HerbsSpices: return "Herbs & Spices";
    case CropCategory::Forage: return "Forage";
  }
  return "All";
}

// ============================================================================
// 3. Simulation State & Plain-Text Disk Persistence (data/farm-state.dat)
// ============================================================================

enum class GrowthStage {
  Empty = 0,
  Seed,
  Seedling,
  Growing,
  Mature
};

enum class WeatherMode {
  Sunny = 0,
  Cloudy,
  Rainy
};

enum class CameraPreset {
  Overview = 0,
  Fields,
  Farmhouse,
  Tractor,
  Free
};

enum class StructureId {
  Farmhouse = 0,
  Barn,
  Pond,
  WaterTower,
  Windmill,
  Tractor,
  Sprinkler
};

struct SelectedEntity {
  enum class Kind { Plot, Structure } kind = Kind::Plot;
  int plotId = 0;
  StructureId structureId = StructureId::Farmhouse;

  SelectedEntity() {}
  SelectedEntity(Kind k, int p, StructureId s) : kind(k), plotId(p), structureId(s) {}

  bool operator==(const SelectedEntity& o) const {
    if (kind != o.kind) return false;
    return kind == Kind::Plot ? plotId == o.plotId : structureId == o.structureId;
  }
};

struct PickResult {
  bool hit = false;
  SelectedEntity entity;
};

struct PlotState {
  int id = 0;
  std::string name;
  std::string cropId;
  float progress = 0.0f;
  GrowthStage stage = GrowthStage::Empty;
  float moisture = 50.0f;
  int harvestsCount = 0;

  PlotState() {}
  PlotState(int id_, const std::string& n, const std::string& c, float p, GrowthStage st, float m, int h)
      : id(id_), name(n), cropId(c), progress(p), stage(st), moisture(m), harvestsCount(h) {}
};

struct FarmStats {
  int totalHarvests = 0;
  int totalYieldKg = 0;
  float waterUsedLiters = 0.0f;
};

struct ActivityLogEntry {
  std::string message;
  std::string timestamp;
};

struct StructureInfo {
  StructureId id;
  const char* title;
  const char* shortLabel;
  const char* category;
  const char* description;
  CameraPreset focusPreset;
};

GrowthStage computeGrowthStage(const std::string& cropId, float progress) {
  if (cropId.empty()) return GrowthStage::Empty;
  if (progress < 25.0f) return GrowthStage::Seed;
  if (progress < 60.0f) return GrowthStage::Seedling;
  if (progress < 100.0f) return GrowthStage::Growing;
  return GrowthStage::Mature;
}

const char* growthStageLabel(GrowthStage stage) {
  switch (stage) {
    case GrowthStage::Empty: return "Fallow Soil";
    case GrowthStage::Seed: return "Seed";
    case GrowthStage::Seedling: return "Seedling";
    case GrowthStage::Growing: return "Growing Plant";
    case GrowthStage::Mature: return "Mature Crop";
  }
  return "Fallow Soil";
}

const char* weatherModeLabel(WeatherMode weather) {
  switch (weather) {
    case WeatherMode::Sunny: return "Sunny";
    case WeatherMode::Cloudy: return "Cloudy";
    case WeatherMode::Rainy: return "Rainy";
  }
  return "Sunny";
}

const StructureInfo& getStructureInfo(StructureId id) {
  static const StructureInfo kStructures[] = {
      {StructureId::Farmhouse, "Farmhouse & Homestead", "Farmhouse", "Operations Residence",
       "Central farm residence overlooking the cultivated fields with timber porch and brick chimney.",
       CameraPreset::Farmhouse},
      {StructureId::Barn, "Gambrel Barn & Grain Silo", "Barn & Silo", "Harvest Storage",
       "Timber-framed storage barn paired with a galvanized steel silo for harvested grain and produce.",
       CameraPreset::Overview},
      {StructureId::Pond, "Irrigation Pond & Pump Shed", "Pond & Pump", "Water Reservoir",
       "Natural farm basin and wooden pump station feeding water into the field sprinkler manifold.",
       CameraPreset::Overview},
      {StructureId::WaterTower, "Elevated Water Tower", "Water Tower", "Gravity Pressure Reserve",
       "Timber-legged gravity reservoir maintaining steady water pressure for crop irrigation.",
       CameraPreset::Overview},
      {StructureId::Windmill, "Farm Windmill Turbine", "Windmill", "Wind & Weather Gauge",
       "Eight-blade steel rotor whose spin speed responds dynamically to Sunny, Cloudy, and Rainy wind conditions.",
       CameraPreset::Overview},
      {StructureId::Tractor, "Field Tractor", "Tractor", "Agricultural Machinery",
       "Articulated farm tractor circulating continuously along the compacted gravel perimeter track.",
       CameraPreset::Tractor},
      {StructureId::Sprinkler, "Dual Rotating Sprinklers", "Sprinklers", "Field Irrigation System",
       "Brass twin-arm irrigation heads dispersing water droplets to raise plot soil moisture.",
       CameraPreset::Fields},
  };
  int idx = clampi(static_cast<int>(id), 0, 6);
  return kStructures[idx];
}

void ensureParentDir(const std::string& filePath) {
  std::size_t slash = filePath.find_last_of("/\\");
  if (slash == std::string::npos || slash == 0) return;
  std::string dir = filePath.substr(0, slash);
#ifdef _WIN32
  _mkdir(dir.c_str());
#else
  mkdir(dir.c_str(), 0755);
#endif
}

class FarmSimulation {
 public:
  FarmSimulation() { reset(); }

  void reset() {
    plots_.clear();
    plots_.push_back({0, "Plot 1", "rice", 35.0f, GrowthStage::Seedling, 74.0f, 0});
    plots_.push_back({1, "Plot 2", "corn", 72.0f, GrowthStage::Growing, 64.0f, 0});
    plots_.push_back({2, "Plot 3", "", 0.0f, GrowthStage::Empty, 45.0f, 0});
    plots_.push_back({3, "Plot 4", "tomato", 100.0f, GrowthStage::Mature, 74.0f, 0});
    plots_.push_back({4, "Plot 5", "sunflower", 52.0f, GrowthStage::Seedling, 60.0f, 0});
    plots_.push_back({5, "Plot 6", "", 0.0f, GrowthStage::Empty, 42.0f, 0});
    stats_ = FarmStats();
    weather_ = WeatherMode::Sunny;
    irrigationOn_ = false;
    simRunning_ = true;
    simSpeed_ = 1;
    tractorRunning_ = true;
    log_.clear();
    appendLog("Farm initialized with 6 plots and 105 crops");
  }

  void step(float realDeltaSec) {
    float dt = std::min(realDeltaSec, 0.25f) * static_cast<float>(simSpeed_);
    if (dt <= 0.0f) return;

    if (irrigationOn_) {
      stats_.waterUsedLiters += 14.0f * dt;
    }

    for (auto& p : plots_) {
      float moistureDelta = 0.0f;
      if (irrigationOn_) {
        moistureDelta += 5.2f * dt;
      }
      if (weather_ == WeatherMode::Rainy) {
        moistureDelta += 3.6f * dt;
      } else if (weather_ == WeatherMode::Sunny && !irrigationOn_) {
        moistureDelta -= 1.3f * dt;
      } else if (weather_ == WeatherMode::Cloudy && !irrigationOn_) {
        moistureDelta -= 0.45f * dt;
      }

      p.moisture = clampf(p.moisture + moistureDelta, 15.0f, 98.0f);

      if (simRunning_ && !p.cropId.empty() && p.progress < 100.0f) {
        const CropInfo* info = findCropById(p.cropId);
        float baseRate = info ? info->growthRatePerSec : 4.0f;
        float moistureFactor = p.moisture >= 42.0f ? 1.0f : (p.moisture >= 26.0f ? 0.6f : 0.25f);
        float weatherFactor = weather_ == WeatherMode::Sunny ? 1.12f : (weather_ == WeatherMode::Cloudy ? 0.9f : 0.85f);
        p.progress = std::min(100.0f, p.progress + baseRate * moistureFactor * weatherFactor * dt);
        p.stage = computeGrowthStage(p.cropId, p.progress);
      }
    }
  }

  void plantPlot(int plotId, const std::string& cropId) {
    if (plotId < 0 || plotId >= static_cast<int>(plots_.size())) return;
    const CropInfo* info = findCropById(cropId);
    if (!info) return;
    PlotState& p = plots_[plotId];
    p.cropId = info->id;
    p.progress = 8.0f;
    p.stage = GrowthStage::Seed;
    appendLog("Planted " + info->label + " in " + p.name);
  }

  void plantEmptyPlots(const std::string& cropId) {
    const CropInfo* info = findCropById(cropId);
    if (!info) return;
    int count = 0;
    for (auto& p : plots_) {
      if (p.cropId.empty()) {
        p.cropId = info->id;
        p.progress = 8.0f;
        p.stage = GrowthStage::Seed;
        ++count;
      }
    }
    if (count > 0) {
      appendLog("Planted " + info->label + " in " + std::to_string(count) + " empty plots");
    }
  }

  void harvestPlot(int plotId) {
    if (plotId < 0 || plotId >= static_cast<int>(plots_.size())) return;
    PlotState& p = plots_[plotId];
    if (p.cropId.empty() || p.stage != GrowthStage::Mature) return;
    const CropInfo* info = findCropById(p.cropId);
    int yieldKg = info ? info->yieldKg : 35;
    std::string label = info ? info->label : p.cropId;

    stats_.totalHarvests += 1;
    stats_.totalYieldKg += yieldKg;
    p.harvestsCount += 1;
    p.cropId.clear();
    p.progress = 0.0f;
    p.stage = GrowthStage::Empty;
    appendLog("Harvested " + label + " from " + p.name + " (+" + std::to_string(yieldKg) + " kg)");
  }

  void harvestAllMature() {
    int count = 0;
    int totalKg = 0;
    for (auto& p : plots_) {
      if (!p.cropId.empty() && p.stage == GrowthStage::Mature) {
        const CropInfo* info = findCropById(p.cropId);
        int yieldKg = info ? info->yieldKg : 35;
        totalKg += yieldKg;
        p.harvestsCount += 1;
        p.cropId.clear();
        p.progress = 0.0f;
        p.stage = GrowthStage::Empty;
        ++count;
      }
    }
    if (count > 0) {
      stats_.totalHarvests += count;
      stats_.totalYieldKg += totalKg;
      appendLog("Harvested " + std::to_string(count) + " ready plots (+" + std::to_string(totalKg) + " kg)");
    }
  }

  void clearPlot(int plotId) {
    if (plotId < 0 || plotId >= static_cast<int>(plots_.size())) return;
    PlotState& p = plots_[plotId];
    p.cropId.clear();
    p.progress = 0.0f;
    p.stage = GrowthStage::Empty;
    appendLog("Cleared " + p.name);
  }

  void setWeather(WeatherMode w) {
    if (weather_ != w) {
      weather_ = w;
      appendLog(std::string("Weather switched to ") + weatherModeLabel(w));
    }
  }

  void cycleWeather() {
    int next = (static_cast<int>(weather_) + 1) % 3;
    setWeather(static_cast<WeatherMode>(next));
  }

  void toggleIrrigation() {
    irrigationOn_ = !irrigationOn_;
    appendLog(std::string("Sprinklers turned ") + (irrigationOn_ ? "ON" : "OFF"));
  }

  void toggleSimRunning() { simRunning_ = !simRunning_; }

  void setSimSpeed(int speed) {
    if (speed == 1 || speed == 2 || speed == 5) simSpeed_ = speed;
  }

  void toggleTractor() { tractorRunning_ = !tractorRunning_; }

  bool saveToDisk(const std::string& path = "data/farm-state.dat") const {
    ensureParentDir(path);
    std::string tmpPath = path + ".tmp";
    std::ofstream out(tmpPath.c_str(), std::ios::trunc);
    if (!out.is_open()) return false;

    out << "FARM_STATE_V1\n";
    out << stats_.totalHarvests << ' ' << stats_.totalYieldKg << ' ' << stats_.waterUsedLiters << '\n';
    out << static_cast<int>(weather_) << ' ' << (irrigationOn_ ? 1 : 0) << ' '
        << (simRunning_ ? 1 : 0) << ' ' << simSpeed_ << ' ' << (tractorRunning_ ? 1 : 0) << '\n';

    for (const auto& plot : plots_) {
      out << "PLOT " << plot.id << ' ' << (plot.cropId.empty() ? "-" : plot.cropId) << ' '
          << plot.progress << ' ' << plot.moisture << ' ' << plot.harvestsCount << '\n';
    }
    for (const auto& entry : log_) {
      out << "LOG " << entry.timestamp << '|' << entry.message << '\n';
    }
    out.close();

    std::remove(path.c_str());
    return std::rename(tmpPath.c_str(), path.c_str()) == 0;
  }

  bool loadFromDisk(const std::string& path = "data/farm-state.dat") {
    std::ifstream in(path.c_str());
    if (!in.is_open()) return false;

    std::string header;
    std::getline(in, header);
    if (header != "FARM_STATE_V1") return false;

    FarmStats loadedStats;
    if (!(in >> loadedStats.totalHarvests >> loadedStats.totalYieldKg >> loadedStats.waterUsedLiters)) {
      return false;
    }

    int wInt = 0, irr = 0, simRun = 1, spd = 1, trac = 1;
    if (!(in >> wInt >> irr >> simRun >> spd >> trac)) {
      return false;
    }
    std::string dummy;
    std::getline(in, dummy);

    std::vector<PlotState> loadedPlots = plots_;
    std::deque<ActivityLogEntry> loadedLog;

    std::string line;
    while (std::getline(in, line)) {
      if (line.rfind("PLOT ", 0) == 0) {
        std::istringstream iss(line.substr(5));
        int id = -1, harvests = 0;
        std::string crop;
        float prog = 0.0f, moist = 50.0f;
        if (iss >> id >> crop >> prog >> moist >> harvests) {
          if (id >= 0 && id < static_cast<int>(loadedPlots.size())) {
            if (crop == "-" || !findCropById(crop)) crop.clear();
            prog = crop.empty() ? 0.0f : clampf(prog, 0.0f, 100.0f);
            moist = clampf(moist, 15.0f, 98.0f);
            loadedPlots[id].cropId = crop;
            loadedPlots[id].progress = prog;
            loadedPlots[id].moisture = moist;
            loadedPlots[id].harvestsCount = std::max(0, harvests);
            loadedPlots[id].stage = computeGrowthStage(crop, prog);
          }
        }
      } else if (line.rfind("LOG ", 0) == 0) {
        std::string payload = line.substr(4);
        std::size_t bar = payload.find('|');
        if (bar != std::string::npos && loadedLog.size() < 24) {
          loadedLog.push_back({payload.substr(bar + 1), payload.substr(0, bar)});
        }
      }
    }

    plots_ = loadedPlots;
    stats_ = loadedStats;
    weather_ = (wInt >= 0 && wInt <= 2) ? static_cast<WeatherMode>(wInt) : WeatherMode::Sunny;
    irrigationOn_ = (irr != 0);
    simRunning_ = (simRun != 0);
    simSpeed_ = (spd == 1 || spd == 2 || spd == 5) ? spd : 1;
    tractorRunning_ = (trac != 0);
    if (!loadedLog.empty()) {
      log_ = loadedLog;
    }
    return true;
  }

  const std::vector<PlotState>& plots() const { return plots_; }
  const FarmStats& stats() const { return stats_; }
  const std::deque<ActivityLogEntry>& activityLog() const { return log_; }

  WeatherMode weather() const { return weather_; }
  bool irrigationOn() const { return irrigationOn_; }
  bool simRunning() const { return simRunning_; }
  int simSpeed() const { return simSpeed_; }
  bool tractorRunning() const { return tractorRunning_; }

  int activePlotCount() const {
    int c = 0;
    for (const auto& p : plots_) if (!p.cropId.empty()) ++c;
    return c;
  }

  int maturePlotCount() const {
    int c = 0;
    for (const auto& p : plots_) if (p.stage == GrowthStage::Mature) ++c;
    return c;
  }

  int emptyPlotCount() const {
    int c = 0;
    for (const auto& p : plots_) if (p.cropId.empty()) ++c;
    return c;
  }

  int averageMoisture() const {
    if (plots_.empty()) return 0;
    float sum = 0.0f;
    for (const auto& p : plots_) sum += p.moisture;
    return static_cast<int>(sum / static_cast<float>(plots_.size()) + 0.5f);
  }

 private:
  void appendLog(const std::string& msg) {
    log_.push_front({msg, currentTimeString()});
    while (log_.size() > 24) {
      log_.pop_back();
    }
  }

  static std::string currentTimeString() {
    std::time_t now = std::time(nullptr);
    std::tm* tmPtr = std::localtime(&now);
    char buf[16];
    if (tmPtr) {
      std::snprintf(buf, sizeof(buf), "%02d:%02d:%02d", tmPtr->tm_hour, tmPtr->tm_min, tmPtr->tm_sec);
    } else {
      std::snprintf(buf, sizeof(buf), "00:00:00");
    }
    return std::string(buf);
  }

  std::vector<PlotState> plots_;
  FarmStats stats_;
  WeatherMode weather_ = WeatherMode::Sunny;
  bool irrigationOn_ = false;
  bool simRunning_ = true;
  int simSpeed_ = 1;
  bool tractorRunning_ = true;
  std::deque<ActivityLogEntry> log_;
};

// ============================================================================
// 4. Procedural OpenGL Textures
// ============================================================================

inline unsigned int hash2D(int x, int y, unsigned int seed) {
  unsigned int h = static_cast<unsigned int>(x * 374761393 + y * 668265263) ^ seed;
  h = (h ^ (h >> 13)) * 1274126177u;
  return h ^ (h >> 16);
}

inline float noise01(int x, int y, unsigned int seed) {
  return static_cast<float>(hash2D(x, y, seed) & 0xFFFFu) / 65535.0f;
}

GLuint uploadTextureRGBA(int w, int h, const std::vector<unsigned char>& pixels, bool repeat) {
  GLuint tex = 0;
  glGenTextures(1, &tex);
  glBindTexture(GL_TEXTURE_2D, tex);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, repeat ? GL_REPEAT : GL_CLAMP);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, repeat ? GL_REPEAT : GL_CLAMP);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
  return tex;
}

struct FarmTextures {
  GLuint grass = 0;
  GLuint soil = 0;
  GLuint gravel = 0;
  GLuint wood = 0;
  GLuint barnWood = 0;
  GLuint clapboard = 0;
  GLuint shingles = 0;
  GLuint water = 0;
  GLuint plotSign[6] = {0, 0, 0, 0, 0, 0};

  void init() {
    grass = createGrassTexture();
    soil = createSoilTexture();
    gravel = createGravelTexture();
    wood = createPlankTexture(145, 98, 60, 16, 201);
    barnWood = createPlankTexture(168, 42, 42, 16, 307);
    clapboard = createPlankTexture(232, 226, 212, 14, 409);
    shingles = createPlankTexture(72, 62, 56, 12, 503);
    water = createWaterTexture();
    for (int i = 0; i < 6; ++i) {
      plotSign[i] = createPlotSignTexture(i + 1);
    }
  }

  void destroy() {
    GLuint all[] = {grass, soil, gravel, wood, barnWood, clapboard, shingles, water,
                    plotSign[0], plotSign[1], plotSign[2], plotSign[3], plotSign[4], plotSign[5]};
    glDeleteTextures(14, all);
    grass = soil = gravel = wood = barnWood = clapboard = shingles = water = 0;
    for (int i = 0; i < 6; ++i) plotSign[i] = 0;
  }

 private:
  static GLuint createGrassTexture() {
    const int W = 128;
    std::vector<unsigned char> px(W * W * 4);
    for (int y = 0; y < W; ++y) {
      for (int x = 0; x < W; ++x) {
        float n = noise01(x / 2, y / 2, 11) * 0.65f + noise01(x, y, 29) * 0.35f;
        int idx = (y * W + x) * 4;
        px[idx] = static_cast<unsigned char>(clampi(static_cast<int>(64 + n * 34), 0, 255));
        px[idx + 1] = static_cast<unsigned char>(clampi(static_cast<int>(126 + n * 48), 0, 255));
        px[idx + 2] = static_cast<unsigned char>(clampi(static_cast<int>(48 + n * 24), 0, 255));
        px[idx + 3] = 255;
      }
    }
    return uploadTextureRGBA(W, W, px, true);
  }

  static GLuint createSoilTexture() {
    const int W = 128;
    std::vector<unsigned char> px(W * W * 4);
    for (int y = 0; y < W; ++y) {
      float ridge = std::sin(static_cast<float>(y) * 0.45f) * 18.0f;
      for (int x = 0; x < W; ++x) {
        float grain = (noise01(x, y, 71) - 0.5f) * 26.0f;
        int idx = (y * W + x) * 4;
        px[idx] = static_cast<unsigned char>(clampi(static_cast<int>(142 + ridge + grain), 0, 255));
        px[idx + 1] = static_cast<unsigned char>(clampi(static_cast<int>(102 + ridge * 0.8f + grain * 0.8f), 0, 255));
        px[idx + 2] = static_cast<unsigned char>(clampi(static_cast<int>(70 + ridge * 0.6f + grain * 0.6f), 0, 255));
        px[idx + 3] = 255;
      }
    }
    return uploadTextureRGBA(W, W, px, true);
  }

  static GLuint createGravelTexture() {
    const int W = 128;
    std::vector<unsigned char> px(W * W * 4);
    for (int y = 0; y < W; ++y) {
      for (int x = 0; x < W; ++x) {
        float p = noise01(x / 2, y / 2, 103);
        int shade = static_cast<int>(138 + p * 44);
        int idx = (y * W + x) * 4;
        px[idx] = static_cast<unsigned char>(clampi(shade + 10, 0, 255));
        px[idx + 1] = static_cast<unsigned char>(clampi(shade + 2, 0, 255));
        px[idx + 2] = static_cast<unsigned char>(clampi(shade - 14, 0, 255));
        px[idx + 3] = 255;
      }
    }
    return uploadTextureRGBA(W, W, px, true);
  }

  static GLuint createPlankTexture(int baseR, int baseG, int baseB, int plankDiv, unsigned int seed) {
    const int W = 128;
    std::vector<unsigned char> px(W * W * 4);
    for (int y = 0; y < W; ++y) {
      bool seam = (y % plankDiv == 0);
      for (int x = 0; x < W; ++x) {
        float grain = std::sin(static_cast<float>(x) * 0.14f + noise01(x / 8, y / plankDiv, seed) * 5.0f) * 10.0f;
        float delta = seam ? -28.0f : grain;
        int idx = (y * W + x) * 4;
        px[idx] = static_cast<unsigned char>(clampi(baseR + static_cast<int>(delta), 0, 255));
        px[idx + 1] = static_cast<unsigned char>(clampi(baseG + static_cast<int>(delta), 0, 255));
        px[idx + 2] = static_cast<unsigned char>(clampi(baseB + static_cast<int>(delta), 0, 255));
        px[idx + 3] = 255;
      }
    }
    return uploadTextureRGBA(W, W, px, true);
  }

  static GLuint createWaterTexture() {
    const int W = 128;
    std::vector<unsigned char> px(W * W * 4);
    for (int y = 0; y < W; ++y) {
      for (int x = 0; x < W; ++x) {
        float wave = std::sin(static_cast<float>(x) * 0.25f + std::cos(static_cast<float>(y) * 0.22f) * 2.0f);
        int idx = (y * W + x) * 4;
        px[idx] = static_cast<unsigned char>(clampi(static_cast<int>(36 + wave * 10), 0, 255));
        px[idx + 1] = static_cast<unsigned char>(clampi(static_cast<int>(138 + wave * 18), 0, 255));
        px[idx + 2] = static_cast<unsigned char>(clampi(static_cast<int>(198 + wave * 20), 0, 255));
        px[idx + 3] = 220;
      }
    }
    return uploadTextureRGBA(W, W, px, true);
  }

  static GLuint createPlotSignTexture(int plotNumber) {
    static const uint8_t kDigit5x7[6][7] = {
        {0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E},
        {0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F},
        {0x1F, 0x02, 0x04, 0x06, 0x01, 0x11, 0x0E},
        {0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02},
        {0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E},
        {0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E},
    };
    const int W = 64, H = 64;
    std::vector<unsigned char> px(W * H * 4);
    for (int y = 0; y < H; ++y) {
      for (int x = 0; x < W; ++x) {
        bool border = (x < 4 || x >= W - 4 || y < 4 || y >= H - 4);
        int idx = (y * W + x) * 4;
        px[idx] = border ? 217 : 15;
        px[idx + 1] = border ? 119 : 23;
        px[idx + 2] = border ? 6 : 42;
        px[idx + 3] = 255;
      }
    }
    int digitIdx = clampi(plotNumber - 1, 0, 5);
    const int scale = 5;
    const int startX = (W - 5 * scale) / 2;
    const int startY = (H - 7 * scale) / 2;
    for (int row = 0; row < 7; ++row) {
      for (int col = 0; col < 5; ++col) {
        if (kDigit5x7[digitIdx][row] & (1 << (4 - col))) {
          for (int dy = 0; dy < scale; ++dy) {
            for (int dx = 0; dx < scale; ++dx) {
              int pxX = startX + col * scale + dx;
              int pxY = startY + (6 - row) * scale + dy;
              int idx = (pxY * W + pxX) * 4;
              px[idx] = 248;
              px[idx + 1] = 250;
              px[idx + 2] = 252;
              px[idx + 3] = 255;
            }
          }
        }
      }
    }
    return uploadTextureRGBA(W, H, px, false);
  }
};

// ============================================================================
// 5. 3D OpenGL Scene Renderer & Raycast Picking
// ============================================================================

static const float kPlotCoords[6][2] = {
    {-4.6f, 0.2f},
    {0.0f, 0.2f},
    {4.6f, 0.2f},
    {-4.6f, 5.4f},
    {0.0f, 5.4f},
    {4.6f, 5.4f},
};

static const float kSprinklerCoords[2][2] = {
    {-2.3f, 2.8f},
    {2.3f, 2.8f},
};

void setColorHex(unsigned int hex, float alpha = 1.0f) {
  ColorRGB c = hexToRgb(hex);
  glColor4f(c.r, c.g, c.b, alpha);
}

void drawTexturedBox(float sx, float sy, float sz, float uScale = 1.0f, float vScale = 1.0f) {
  float hx = sx * 0.5f;
  float hy = sy * 0.5f;
  float hz = sz * 0.5f;

  glBegin(GL_QUADS);
  glNormal3f(0, 0, 1);
  glTexCoord2f(0, 0); glVertex3f(-hx, -hy, hz);
  glTexCoord2f(uScale, 0); glVertex3f(hx, -hy, hz);
  glTexCoord2f(uScale, vScale); glVertex3f(hx, hy, hz);
  glTexCoord2f(0, vScale); glVertex3f(-hx, hy, hz);

  glNormal3f(0, 0, -1);
  glTexCoord2f(0, 0); glVertex3f(hx, -hy, -hz);
  glTexCoord2f(uScale, 0); glVertex3f(-hx, -hy, -hz);
  glTexCoord2f(uScale, vScale); glVertex3f(-hx, hy, -hz);
  glTexCoord2f(0, vScale); glVertex3f(hx, hy, -hz);

  glNormal3f(1, 0, 0);
  glTexCoord2f(0, 0); glVertex3f(hx, -hy, hz);
  glTexCoord2f(uScale, 0); glVertex3f(hx, -hy, -hz);
  glTexCoord2f(uScale, vScale); glVertex3f(hx, hy, -hz);
  glTexCoord2f(0, vScale); glVertex3f(hx, hy, hz);

  glNormal3f(-1, 0, 0);
  glTexCoord2f(-uScale, 0); glVertex3f(-hx, -hy, -hz);
  glTexCoord2f(0, 0); glVertex3f(-hx, -hy, hz);
  glTexCoord2f(0, vScale); glVertex3f(-hx, hy, hz);
  glTexCoord2f(-uScale, vScale); glVertex3f(-hx, hy, -hz);

  glNormal3f(0, 1, 0);
  glTexCoord2f(0, 0); glVertex3f(-hx, hy, hz);
  glTexCoord2f(uScale, 0); glVertex3f(hx, hy, hz);
  glTexCoord2f(uScale, vScale); glVertex3f(hx, hy, -hz);
  glTexCoord2f(0, vScale); glVertex3f(-hx, hy, -hz);

  glNormal3f(0, -1, 0);
  glTexCoord2f(0, 0); glVertex3f(-hx, -hy, -hz);
  glTexCoord2f(uScale, 0); glVertex3f(hx, -hy, -hz);
  glTexCoord2f(uScale, vScale); glVertex3f(hx, -hy, hz);
  glTexCoord2f(0, vScale); glVertex3f(-hx, -hy, hz);
  glEnd();
}

void drawCylinder(GLUquadric* q, float rBottom, float rTop, float height, int slices = 14) {
  glPushMatrix();
  glRotatef(-90.0f, 1.0f, 0.0f, 0.0f);
  gluCylinder(q, rBottom, rTop, height, slices, 1);
  if (rBottom > 0.001f) {
    glPushMatrix();
    glRotatef(180.0f, 1.0f, 0.0f, 0.0f);
    gluDisk(q, 0.0, rBottom, slices, 1);
    glPopMatrix();
  }
  if (rTop > 0.001f) {
    glPushMatrix();
    glTranslatef(0.0f, 0.0f, height);
    gluDisk(q, 0.0, rTop, slices, 1);
    glPopMatrix();
  }
  glPopMatrix();
}

void drawSelectionRing(GLUquadric* q, float innerR, float outerR, unsigned int hex) {
  glDisable(GL_LIGHTING);
  setColorHex(hex, 0.9f);
  glPushMatrix();
  glTranslatef(0.0f, 0.06f, 0.0f);
  glRotatef(-90.0f, 1.0f, 0.0f, 0.0f);
  gluDisk(q, innerR, outerR, 28, 1);
  glPopMatrix();
  glEnable(GL_LIGHTING);
}

struct PickTarget {
  SelectedEntity entity;
  AABB box;
};

std::vector<PickTarget> buildPickTargets(const Vec3& tractorPos) {
  std::vector<PickTarget> targets;
  for (int i = 0; i < 6; ++i) {
    float px = kPlotCoords[i][0];
    float pz = kPlotCoords[i][1];
    SelectedEntity e;
    e.kind = SelectedEntity::Kind::Plot;
    e.plotId = i;
    targets.push_back({e, {Vec3(px - 1.95f, 0.0f, pz - 1.95f), Vec3(px + 1.95f, 1.45f, pz + 1.95f)}});
  }
  auto addStruct = [&](StructureId id, Vec3 minP, Vec3 maxP) {
    SelectedEntity e;
    e.kind = SelectedEntity::Kind::Structure;
    e.structureId = id;
    targets.push_back({e, {minP, maxP}});
  };
  addStruct(StructureId::Farmhouse, Vec3(-10.9f, 0.0f, -10.8f), Vec3(-4.1f, 5.8f, -5.0f));
  addStruct(StructureId::Barn, Vec3(3.8f, 0.0f, -11.4f), Vec3(11.8f, 7.2f, -5.2f));
  addStruct(StructureId::Pond, Vec3(-13.5f, 0.0f, 0.0f), Vec3(-8.2f, 2.5f, 5.2f));
  addStruct(StructureId::WaterTower, Vec3(9.2f, 0.0f, 0.4f), Vec3(12.4f, 6.8f, 3.6f));
  addStruct(StructureId::Windmill, Vec3(10.2f, 0.0f, 5.4f), Vec3(13.6f, 9.2f, 8.8f));
  addStruct(StructureId::Tractor,
            Vec3(tractorPos.x - 1.8f, 0.0f, tractorPos.z - 1.8f),
            Vec3(tractorPos.x + 1.8f, 2.5f, tractorPos.z + 1.8f));
  for (int i = 0; i < 2; ++i) {
    float sx = kSprinklerCoords[i][0];
    float sz = kSprinklerCoords[i][1];
    addStruct(StructureId::Sprinkler,
              Vec3(sx - 0.55f, 0.0f, sz - 0.55f),
              Vec3(sx + 0.55f, 1.5f, sz + 0.55f));
  }
  return targets;
}

class FarmSceneRenderer {
 public:
  FarmSceneRenderer() {
    tractorTrack_ = {
        Vec3(-12.0f, 0.0f, -2.8f),
        Vec3(0.0f, 0.0f, -3.0f),
        Vec3(12.0f, 0.0f, -2.8f),
        Vec3(14.0f, 0.0f, 3.2f),
        Vec3(12.0f, 0.0f, 10.2f),
        Vec3(0.0f, 0.0f, 10.5f),
        Vec3(-12.0f, 0.0f, 10.2f),
        Vec3(-14.2f, 0.0f, 3.4f),
    };
    rainDrops_.resize(360);
    for (int i = 0; i < 360; ++i) {
      rainDrops_[i] = {
          static_cast<float>((i * 73) % 44) - 22.0f,
          static_cast<float>((i * 37) % 18),
          static_cast<float>((i * 97) % 36) - 18.0f,
          14.0f + static_cast<float>(i % 7) * 1.4f,
      };
    }
    waterDroplets_.resize(280);
    for (int i = 0; i < 280; ++i) {
      waterDroplets_[i].sprinklerIdx = i % 2;
      waterDroplets_[i].age = static_cast<float>(i) / 280.0f;
      waterDroplets_[i].life = 0.92f + static_cast<float>(i % 5) * 0.05f;
    }
    clouds_ = {
        {-16.0f, 13.5f, -12.0f, 1.25f, 0.55f},
        {-4.0f, 14.5f, -15.0f, 1.45f, 0.42f},
        {8.0f, 13.8f, -10.0f, 1.15f, 0.65f},
        {18.0f, 15.0f, -14.0f, 1.35f, 0.48f},
        {-10.0f, 14.2f, 12.0f, 1.1f, 0.52f},
    };
  }

  ~FarmSceneRenderer() { destroy(); }

  void init() {
    textures_.init();
    quadric_ = gluNewQuadric();
    gluQuadricNormals(quadric_, GLU_SMOOTH);
    gluQuadricTexture(quadric_, GL_TRUE);

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_NORMALIZE);
    glEnable(GL_COLOR_MATERIAL);
    glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
    glShadeModel(GL_SMOOTH);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
  }

  void destroy() {
    if (quadric_) {
      gluDeleteQuadric(quadric_);
      quadric_ = nullptr;
    }
    textures_.destroy();
  }

  void setCameraPreset(CameraPreset preset) {
    activePreset_ = preset;
    switch (preset) {
      case CameraPreset::Overview:
        targetYaw_ = 0.56f; targetPitch_ = 0.52f; targetDist_ = 28.0f;
        targetLook_ = Vec3(0.0f, 0.8f, 1.5f);
        presetTransition_ = true;
        break;
      case CameraPreset::Fields:
        targetYaw_ = 0.16f; targetPitch_ = 0.62f; targetDist_ = 16.5f;
        targetLook_ = Vec3(0.0f, 0.6f, 2.8f);
        presetTransition_ = true;
        break;
      case CameraPreset::Farmhouse:
        targetYaw_ = 0.65f; targetPitch_ = 0.36f; targetDist_ = 14.5f;
        targetLook_ = Vec3(-7.5f, 1.8f, -7.8f);
        presetTransition_ = true;
        break;
      case CameraPreset::Tractor:
      case CameraPreset::Free:
        presetTransition_ = false;
        break;
    }
  }

  CameraPreset activeCameraPreset() const { return activePreset_; }

  void orbitBy(float dYawRad, float dPitchRad) {
    activePreset_ = CameraPreset::Free;
    presetTransition_ = false;
    camYaw_ += dYawRad;
    camPitch_ = clampf(camPitch_ + dPitchRad, 0.18f, 1.32f);
  }

  void panBy(float dxScreen, float dyScreen) {
    activePreset_ = CameraPreset::Free;
    presetTransition_ = false;
    float rightX = std::cos(camYaw_);
    float rightZ = -std::sin(camYaw_);
    float fwdX = -std::sin(camYaw_);
    float fwdZ = -std::cos(camYaw_);
    float panScale = camDist_ * 0.0014f;
    camTarget_.x = clampf(camTarget_.x - (rightX * dxScreen - fwdX * dyScreen) * panScale, -16.0f, 16.0f);
    camTarget_.z = clampf(camTarget_.z - (rightZ * dxScreen - fwdZ * dyScreen) * panScale, -16.0f, 16.0f);
  }

  void zoomBy(float factor) {
    camDist_ = clampf(camDist_ * factor, 8.0f, 48.0f);
    targetDist_ = camDist_;
  }

  void update(float dt, const FarmSimulation& sim) {
    elapsed_ += dt;
    float windScale = sim.weather() == WeatherMode::Rainy ? 2.2f
                    : (sim.weather() == WeatherMode::Cloudy ? 1.35f : 0.85f);
    windmillAngle_ += dt * 42.0f * windScale;
    if (windmillAngle_ > 360.0f) windmillAngle_ -= 360.0f;

    const auto& plots = sim.plots();
    for (int i = 0; i < 6 && i < static_cast<int>(plots.size()); ++i) {
      if (std::fabs(displayProgress_[i] - plots[i].progress) > 0.05f) {
        displayProgress_[i] = dampf(displayProgress_[i], plots[i].progress, 8.0f, dt);
      } else {
        displayProgress_[i] = plots[i].progress;
      }
    }

    if (sim.tractorRunning()) {
      tractorT_ += dt * 0.035f * static_cast<float>(sim.simSpeed());
      if (tractorT_ >= 1.0f) tractorT_ -= 1.0f;
    }
    Vec3 pos = catmullRomClosed(tractorTrack_, tractorT_);
    Vec3 nextPos = catmullRomClosed(tractorTrack_, tractorT_ + 0.005f);
    tractorPos_ = pos;
    tractorYaw_ = std::atan2(nextPos.x - pos.x, nextPos.z - pos.z) * (180.0f / kPi);

    if (sim.irrigationOn()) {
      sprinklerAngle_ += dt * 3.4f;
      for (int i = 0; i < static_cast<int>(waterDroplets_.size()); ++i) {
        auto& d = waterDroplets_[i];
        d.age += dt;
        if (!d.active || d.age >= d.life || d.y < 0.08f) {
          d.active = true;
          d.age = 0.0f;
          float sx = kSprinklerCoords[d.sprinklerIdx][0];
          float sz = kSprinklerCoords[d.sprinklerIdx][1];
          float armSign = (i % 2 == 0) ? 0.0f : kPi;
          float ang = sprinklerAngle_ + d.sprinklerIdx * 1.1f + armSign;
          float spread = static_cast<float>((i * 17) % 10) * 0.025f - 0.12f;
          float speed = 3.2f + static_cast<float>((i * 13) % 7) * 0.28f;
          d.x = sx + std::cos(ang) * 0.28f;
          d.y = 1.18f;
          d.z = sz - std::sin(ang) * 0.28f;
          d.vx = std::cos(ang + spread) * speed;
          d.vy = 2.6f + static_cast<float>((i * 7) % 5) * 0.22f;
          d.vz = -std::sin(ang + spread) * speed;
        } else {
          d.vy -= 9.2f * dt;
          d.x += d.vx * dt;
          d.y += d.vy * dt;
          d.z += d.vz * dt;
        }
      }
    }

    for (auto& c : clouds_) {
      c.x += dt * c.speed * windScale;
      if (c.x > 26.0f) c.x = -26.0f;
    }

    if (sim.weather() == WeatherMode::Rainy) {
      for (auto& r : rainDrops_) {
        r.y -= r.speed * dt;
        if (r.y < 0.0f) r.y = 18.0f;
      }
    }

    if (activePreset_ == CameraPreset::Tractor) {
      camTarget_ = Vec3(dampf(camTarget_.x, tractorPos_.x, 5.0f, dt),
                        dampf(camTarget_.y, 0.9f, 5.0f, dt),
                        dampf(camTarget_.z, tractorPos_.z, 5.0f, dt));
      camDist_ = dampf(camDist_, 11.5f, 4.0f, dt);
      camPitch_ = dampf(camPitch_, 0.42f, 4.0f, dt);
    } else if (presetTransition_) {
      camYaw_ = dampf(camYaw_, targetYaw_, 6.0f, dt);
      camPitch_ = dampf(camPitch_, targetPitch_, 6.0f, dt);
      camDist_ = dampf(camDist_, targetDist_, 6.0f, dt);
      camTarget_ = Vec3(dampf(camTarget_.x, targetLook_.x, 6.0f, dt),
                        dampf(camTarget_.y, targetLook_.y, 6.0f, dt),
                        dampf(camTarget_.z, targetLook_.z, 6.0f, dt));
      if ((camTarget_ - targetLook_).length() < 0.05f && std::fabs(camDist_ - targetDist_) < 0.08f) {
        presetTransition_ = false;
      }
    }
  }

  void render(int vpX, int vpY, int vpW, int vpH,
              const FarmSimulation& sim,
              const SelectedEntity& selected,
              const PickResult& hovered) {
    if (vpW <= 1 || vpH <= 1) return;

    glEnable(GL_SCISSOR_TEST);
    glScissor(vpX, vpY, vpW, vpH);

    setupLightingAndAtmosphere(sim);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    applyCameraMatrices(vpX, vpY, vpW, vpH);

    drawSkyDome(sim.weather());
    drawTerrain();
    drawPerimeterFencesAndTrees();

    auto isStructHigh = [&](StructureId id) -> bool {
      return (selected.kind == SelectedEntity::Kind::Structure && selected.structureId == id) ||
             (hovered.hit && hovered.entity.kind == SelectedEntity::Kind::Structure && hovered.entity.structureId == id);
    };

    drawFarmhouse(isStructHigh(StructureId::Farmhouse));
    drawBarnAndSilo(isStructHigh(StructureId::Barn));
    drawPondAndPump(isStructHigh(StructureId::Pond), sim.irrigationOn());
    drawWaterTower(isStructHigh(StructureId::WaterTower));
    drawWindmill(isStructHigh(StructureId::Windmill));
    drawTractor(isStructHigh(StructureId::Tractor));
    drawCropPlots(sim, selected, hovered);
    drawSprinklers(sim, selected, hovered);
    drawClouds(sim.weather());
    drawRain(sim.weather());

    glDisable(GL_FOG);
    glDisable(GL_SCISSOR_TEST);
  }

  PickResult pickAt(int mouseX, int mouseY, int vpX, int vpY, int vpW, int vpH) const {
    PickResult empty;
    if (mouseX < vpX || vpW <= 1 || vpH <= 1) return empty;

    double winX = static_cast<double>(mouseX);
    double winY = static_cast<double>(vpY + vpH - mouseY);

    double nx = 0, ny = 0, nz = 0;
    double fx = 0, fy = 0, fz = 0;
    if (gluUnProject(winX, winY, 0.0, lastModelview_, lastProjection_, lastViewport_, &nx, &ny, &nz) == GL_FALSE) {
      return empty;
    }
    if (gluUnProject(winX, winY, 1.0, lastModelview_, lastProjection_, lastViewport_, &fx, &fy, &fz) == GL_FALSE) {
      return empty;
    }

    Vec3 origin(static_cast<float>(nx), static_cast<float>(ny), static_cast<float>(nz));
    Vec3 farPt(static_cast<float>(fx), static_cast<float>(fy), static_cast<float>(fz));
    Vec3 dir = (farPt - origin).normalized();

    auto targets = buildPickTargets(tractorPos_);
    float bestT = 1e9f;
    PickResult best;

    for (const auto& item : targets) {
      float tHit = 0.0f;
      if (intersectRayAABB(origin, dir, item.box, tHit) && tHit >= 0.0f && tHit < bestT) {
        bestT = tHit;
        best.hit = true;
        best.entity = item.entity;
      }
    }
    return best;
  }

 private:
  struct RainDrop { float x, y, z, speed; };
  struct WaterDroplet {
    bool active = false;
    int sprinklerIdx = 0;
    float x = 0.0f, y = -10.0f, z = 0.0f;
    float vx = 0.0f, vy = 0.0f, vz = 0.0f;
    float age = 0.0f, life = 1.0f;
  };
  struct CloudData { float x, y, z, scale, speed; };

  void setupLightingAndAtmosphere(const FarmSimulation& sim) {
    ColorRGB skyColor = hexToRgb(0x7ec8f2);
    float sunIntensity = 1.0f;
    float ambientLevel = 0.42f;
    float fogDensity = 0.009f;

    if (sim.weather() == WeatherMode::Cloudy) {
      skyColor = hexToRgb(0x94a3b8);
      sunIntensity = 0.65f;
      ambientLevel = 0.48f;
      fogDensity = 0.015f;
    } else if (sim.weather() == WeatherMode::Rainy) {
      skyColor = hexToRgb(0x52637a);
      sunIntensity = 0.42f;
      ambientLevel = 0.38f;
      fogDensity = 0.022f;
    }

    glClearColor(skyColor.r, skyColor.g, skyColor.b, 1.0f);
    glEnable(GL_FOG);
    GLfloat fogCol[4] = {skyColor.r, skyColor.g, skyColor.b, 1.0f};
    glFogfv(GL_FOG_COLOR, fogCol);
    glFogi(GL_FOG_MODE, GL_EXP2);
    glFogf(GL_FOG_DENSITY, fogDensity);

    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    glEnable(GL_LIGHT1);

    GLfloat globalAmb[4] = {ambientLevel, ambientLevel, ambientLevel * 1.04f, 1.0f};
    glLightModelfv(GL_LIGHT_MODEL_AMBIENT, globalAmb);

    GLfloat sunPos[4] = {18.0f, 26.0f, 14.0f, 0.0f};
    GLfloat sunDiff[4] = {sunIntensity * 1.0f, sunIntensity * 0.96f, sunIntensity * 0.86f, 1.0f};
    GLfloat sunSpec[4] = {0.35f, 0.35f, 0.30f, 1.0f};
    glLightfv(GL_LIGHT0, GL_POSITION, sunPos);
    glLightfv(GL_LIGHT0, GL_DIFFUSE, sunDiff);
    glLightfv(GL_LIGHT0, GL_SPECULAR, sunSpec);

    GLfloat fillPos[4] = {-14.0f, 10.0f, -12.0f, 0.0f};
    GLfloat fillDiff[4] = {0.26f, 0.34f, 0.45f, 1.0f};
    glLightfv(GL_LIGHT1, GL_POSITION, fillPos);
    glLightfv(GL_LIGHT1, GL_DIFFUSE, fillDiff);
  }

  void applyCameraMatrices(int vpX, int vpY, int vpW, int vpH) const {
    glViewport(vpX, vpY, vpW, vpH);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    double aspect = static_cast<double>(std::max(1, vpW)) / static_cast<double>(std::max(1, vpH));
    gluPerspective(45.0, aspect, 0.3, 180.0);

    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();

    float horiz = std::cos(camPitch_) * camDist_;
    float eyeX = camTarget_.x + std::sin(camYaw_) * horiz;
    float eyeY = camTarget_.y + std::sin(camPitch_) * camDist_;
    float eyeZ = camTarget_.z + std::cos(camYaw_) * horiz;

    gluLookAt(eyeX, eyeY, eyeZ, camTarget_.x, camTarget_.y, camTarget_.z, 0.0, 1.0, 0.0);

    glGetDoublev(GL_MODELVIEW_MATRIX, lastModelview_);
    glGetDoublev(GL_PROJECTION_MATRIX, lastProjection_);
    glGetIntegerv(GL_VIEWPORT, lastViewport_);
  }

  void drawSkyDome(WeatherMode weather) {
    if (weather == WeatherMode::Sunny) {
      glDisable(GL_LIGHTING);
      glPushMatrix();
      glTranslatef(18.0f, 22.0f, -24.0f);
      setColorHex(0xfef08a);
      gluSphere(quadric_, 2.2, 16, 12);
      glEnable(GL_LIGHTING);
      glPopMatrix();
    }
  }

  void drawTerrain() {
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, textures_.grass);
    setColorHex(0xdcfce7);

    glBegin(GL_QUADS);
    glNormal3f(0, 1, 0);
    glTexCoord2f(0.0f, 0.0f); glVertex3f(-42.0f, 0.0f, -42.0f);
    glTexCoord2f(22.0f, 0.0f); glVertex3f(42.0f, 0.0f, -42.0f);
    glTexCoord2f(22.0f, 22.0f); glVertex3f(42.0f, 0.0f, 42.0f);
    glTexCoord2f(0.0f, 22.0f); glVertex3f(-42.0f, 0.0f, 42.0f);
    glEnd();

    glBindTexture(GL_TEXTURE_2D, textures_.gravel);
    setColorHex(0xf8fafc);
    glBegin(GL_QUAD_STRIP);
    glNormal3f(0, 1, 0);
    const int steps = 72;
    for (int i = 0; i <= steps; ++i) {
      float t = static_cast<float>(i) / static_cast<float>(steps);
      Vec3 p = catmullRomClosed(tractorTrack_, t);
      Vec3 pNext = catmullRomClosed(tractorTrack_, t + 0.01f);
      Vec3 tangent = (pNext - p).normalized();
      Vec3 side(-tangent.z, 0.0f, tangent.x);
      Vec3 inner = p - side * 1.15f;
      Vec3 outer = p + side * 1.15f;
      glTexCoord2f(t * 24.0f, 0.0f); glVertex3f(inner.x, 0.025f, inner.z);
      glTexCoord2f(t * 24.0f, 1.0f); glVertex3f(outer.x, 0.025f, outer.z);
    }
    glEnd();
    glDisable(GL_TEXTURE_2D);
  }

  void drawPerimeterFencesAndTrees() {
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, textures_.wood);
    setColorHex(0xffffff);

    for (int x = -16; x <= 16; x += 4) {
      for (float zSide : {-16.5f, 16.5f}) {
        glPushMatrix();
        glTranslatef(static_cast<float>(x), 0.45f, zSide);
        drawTexturedBox(0.18f, 0.9f, 0.18f);
        glPopMatrix();
      }
    }
    for (float zSide : {-16.5f, 16.5f}) {
      glPushMatrix();
      glTranslatef(0.0f, 0.65f, zSide);
      drawTexturedBox(32.2f, 0.1f, 0.08f, 8.0f, 1.0f);
      glTranslatef(0.0f, -0.3f, 0.0f);
      drawTexturedBox(32.2f, 0.1f, 0.08f, 8.0f, 1.0f);
      glPopMatrix();
    }
    glDisable(GL_TEXTURE_2D);

    const float treeCoords[8][3] = {
        {-16.5f, -12.0f, 1.1f},
        {-16.8f, -3.5f, 0.95f},
        {-16.5f, 9.0f, 1.15f},
        {16.8f, -11.0f, 1.05f},
        {17.2f, -1.5f, 0.9f},
        {16.6f, 11.5f, 1.2f},
        {-11.5f, -14.8f, 1.0f},
        {12.5f, -14.8f, 1.1f},
    };
    for (const auto& t : treeCoords) {
      glPushMatrix();
      glTranslatef(t[0], 0.0f, t[1]);
      float s = t[2];
      glScalef(s, s, s);
      setColorHex(0x6b4423);
      drawCylinder(quadric_, 0.24f, 0.16f, 1.4f, 10);
      setColorHex(0x2f7d32);
      glPushMatrix();
      glTranslatef(0.0f, 1.2f, 0.0f);
      drawCylinder(quadric_, 1.25f, 0.05f, 1.6f, 10);
      glPopMatrix();
      setColorHex(0x3b913f);
      glPushMatrix();
      glTranslatef(0.0f, 2.2f, 0.0f);
      drawCylinder(quadric_, 0.95f, 0.02f, 1.4f, 10);
      glPopMatrix();
      glPopMatrix();
    }
  }

  void drawFarmhouse(bool highlighted) {
    glPushMatrix();
    glTranslatef(-7.5f, 0.0f, -7.9f);
    if (highlighted) drawSelectionRing(quadric_, 3.5f, 3.85f, 0x38bdf8);

    setColorHex(0x64748b);
    glPushMatrix(); glTranslatef(0.0f, 0.2f, 0.0f); drawTexturedBox(5.6f, 0.4f, 4.4f); glPopMatrix();

    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, textures_.clapboard);
    setColorHex(0xffffff);
    glPushMatrix(); glTranslatef(0.0f, 1.7f, 0.0f); drawTexturedBox(5.2f, 2.6f, 3.8f, 2.0f, 2.0f); glPopMatrix();

    glBindTexture(GL_TEXTURE_2D, textures_.wood);
    setColorHex(0x8f623c);
    glPushMatrix(); glTranslatef(0.0f, 0.28f, 2.45f); drawTexturedBox(5.4f, 0.22f, 1.4f, 2.0f, 1.0f); glPopMatrix();
    for (float px : {-2.3f, -0.8f, 0.8f, 2.3f}) {
      glPushMatrix(); glTranslatef(px, 1.45f, 2.95f); drawTexturedBox(0.14f, 2.3f, 0.14f); glPopMatrix();
    }

    glBindTexture(GL_TEXTURE_2D, textures_.shingles);
    setColorHex(0x8b4513);
    glPushMatrix();
    glTranslatef(0.0f, 3.6f, 0.0f);
    glPushMatrix(); glTranslatef(0.0f, 0.0f, -1.05f); glRotatef(-32.0f, 1.0f, 0.0f, 0.0f); drawTexturedBox(5.8f, 0.18f, 2.8f, 3.0f, 2.0f); glPopMatrix();
    glPushMatrix(); glTranslatef(0.0f, 0.0f, 1.05f); glRotatef(32.0f, 1.0f, 0.0f, 0.0f); drawTexturedBox(5.8f, 0.18f, 2.8f, 3.0f, 2.0f); glPopMatrix();
    glPopMatrix();
    glDisable(GL_TEXTURE_2D);

    setColorHex(0x9a3412);
    glPushMatrix(); glTranslatef(1.75f, 3.8f, -0.8f); drawTexturedBox(0.62f, 1.8f, 0.62f); glPopMatrix();

    setColorHex(0x78350f);
    glPushMatrix(); glTranslatef(0.0f, 1.25f, 1.93f); drawTexturedBox(0.9f, 1.7f, 0.08f); glPopMatrix();

    setColorHex(0xfef08a);
    for (float wx : {-1.55f, 1.55f}) {
      glPushMatrix(); glTranslatef(wx, 1.75f, 1.93f); drawTexturedBox(0.75f, 0.75f, 0.08f); glPopMatrix();
    }
    glPopMatrix();
  }

  void drawBarnAndSilo(bool highlighted) {
    glPushMatrix();
    glTranslatef(7.6f, 0.0f, -8.3f);
    if (highlighted) drawSelectionRing(quadric_, 4.1f, 4.5f, 0x38bdf8);

    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, textures_.barnWood);
    setColorHex(0xffffff);
    glPushMatrix(); glTranslatef(-0.8f, 1.7f, 0.0f); drawTexturedBox(4.8f, 3.4f, 4.4f, 2.0f, 2.0f); glPopMatrix();

    glBindTexture(GL_TEXTURE_2D, textures_.shingles);
    setColorHex(0x475569);
    glPushMatrix(); glTranslatef(-0.8f, 4.1f, -1.1f); glRotatef(-36.0f, 1.0f, 0.0f, 0.0f); drawTexturedBox(5.2f, 0.18f, 3.0f, 3.0f, 2.0f); glPopMatrix();
    glPushMatrix(); glTranslatef(-0.8f, 4.1f, 1.1f); glRotatef(36.0f, 1.0f, 0.0f, 0.0f); drawTexturedBox(5.2f, 0.18f, 3.0f, 3.0f, 2.0f); glPopMatrix();
    glDisable(GL_TEXTURE_2D);

    setColorHex(0xf8fafc);
    glPushMatrix(); glTranslatef(-0.8f, 1.25f, 2.23f); drawTexturedBox(1.8f, 2.2f, 0.08f); glPopMatrix();

    glPushMatrix();
    glTranslatef(2.65f, 0.0f, -0.2f);
    setColorHex(0xcbd5e1);
    drawCylinder(quadric_, 1.15f, 1.15f, 5.2f, 18);
    setColorHex(0x94a3b8);
    glPushMatrix(); glTranslatef(0.0f, 5.2f, 0.0f); gluSphere(quadric_, 1.15, 18, 12); glPopMatrix();
    glPopMatrix();

    glPopMatrix();
  }

  void drawPondAndPump(bool highlighted, bool irrigationOn) {
    glPushMatrix();
    glTranslatef(-10.8f, 0.0f, 2.6f);
    if (highlighted) drawSelectionRing(quadric_, 2.8f, 3.1f, 0x38bdf8);

    setColorHex(0x78553a);
    glPushMatrix(); glTranslatef(0.0f, 0.04f, 0.0f); glRotatef(-90.0f, 1.0f, 0.0f, 0.0f); gluDisk(quadric_, 2.15, 2.65, 24, 1); glPopMatrix();

    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, textures_.water);
    setColorHex(irrigationOn ? 0x38bdf8 : 0x0ea5e9, 0.88f);
    glPushMatrix(); glTranslatef(0.0f, 0.07f, 0.0f); glRotatef(-90.0f, 1.0f, 0.0f, 0.0f); gluDisk(quadric_, 0.0, 2.2, 24, 1); glPopMatrix();

    glBindTexture(GL_TEXTURE_2D, textures_.wood);
    setColorHex(0xffffff);
    glPushMatrix(); glTranslatef(-1.7f, 0.65f, -1.6f); drawTexturedBox(1.3f, 1.3f, 1.3f); glPopMatrix();
    glDisable(GL_TEXTURE_2D);

    setColorHex(0x9a3412);
    glPushMatrix(); glTranslatef(-1.7f, 1.45f, -1.6f); drawTexturedBox(1.55f, 0.24f, 1.55f); glPopMatrix();
    glPopMatrix();
  }

  void drawWaterTower(bool highlighted) {
    glPushMatrix();
    glTranslatef(10.8f, 0.0f, 2.0f);
    if (highlighted) drawSelectionRing(quadric_, 1.7f, 2.0f, 0x38bdf8);

    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, textures_.wood);
    setColorHex(0xffffff);
    for (float lx : {-0.8f, 0.8f}) {
      for (float lz : {-0.8f, 0.8f}) {
        glPushMatrix(); glTranslatef(lx, 1.9f, lz); drawTexturedBox(0.2f, 3.8f, 0.2f); glPopMatrix();
      }
    }
    glPushMatrix(); glTranslatef(0.0f, 3.85f, 0.0f); drawTexturedBox(2.2f, 0.2f, 2.2f); glPopMatrix();
    glDisable(GL_TEXTURE_2D);

    glPushMatrix();
    glTranslatef(0.0f, 3.95f, 0.0f);
    setColorHex(0x38bdf8);
    drawCylinder(quadric_, 1.05f, 1.05f, 1.85f, 18);
    setColorHex(0x1e3a8a);
    glTranslatef(0.0f, 1.85f, 0.0f);
    drawCylinder(quadric_, 1.18f, 0.05f, 0.9f, 18);
    glPopMatrix();

    glPopMatrix();
  }

  void drawWindmill(bool highlighted) {
    glPushMatrix();
    glTranslatef(11.8f, 0.0f, 7.1f);
    if (highlighted) drawSelectionRing(quadric_, 1.5f, 1.8f, 0x38bdf8);

    setColorHex(0x94a3b8);
    for (float lx : {-0.55f, 0.55f}) {
      for (float lz : {-0.55f, 0.55f}) {
        glPushMatrix(); glTranslatef(lx * 0.65f, 3.4f, lz * 0.65f); drawTexturedBox(0.14f, 6.8f, 0.14f); glPopMatrix();
      }
    }

    glPushMatrix();
    glTranslatef(0.0f, 6.9f, 0.0f);
    setColorHex(0xd97706);
    drawTexturedBox(0.75f, 0.75f, 1.15f);

    glPushMatrix();
    glTranslatef(0.0f, 0.0f, 0.65f);
    glRotatef(windmillAngle_, 0.0f, 0.0f, 1.0f);
    setColorHex(0xf8fafc);
    for (int i = 0; i < 8; ++i) {
      glPushMatrix();
      glRotatef(static_cast<float>(i) * 45.0f, 0.0f, 0.0f, 1.0f);
      glTranslatef(0.0f, 1.05f, 0.0f);
      glRotatef(18.0f, 0.0f, 1.0f, 0.0f);
      drawTexturedBox(0.28f, 1.85f, 0.04f);
      glPopMatrix();
    }
    glPopMatrix();
    glPopMatrix();

    glPopMatrix();
  }

  void drawTractor(bool highlighted) {
    glPushMatrix();
    glTranslatef(tractorPos_.x, 0.0f, tractorPos_.z);
    glRotatef(tractorYaw_, 0.0f, 1.0f, 0.0f);
    if (highlighted) drawSelectionRing(quadric_, 1.65f, 1.95f, 0x38bdf8);

    setColorHex(0x16a34a);
    glPushMatrix(); glTranslatef(0.0f, 0.78f, 0.15f); drawTexturedBox(1.15f, 0.62f, 1.95f); glPopMatrix();

    setColorHex(0x0f172a);
    glPushMatrix(); glTranslatef(0.0f, 1.48f, -0.35f); drawTexturedBox(1.02f, 0.92f, 0.98f); glPopMatrix();
    setColorHex(0x93c5fd, 0.72f);
    glPushMatrix(); glTranslatef(0.0f, 1.52f, -0.35f); drawTexturedBox(1.05f, 0.62f, 0.85f); glPopMatrix();

    setColorHex(0x334155);
    glPushMatrix(); glTranslatef(0.38f, 1.1f, 0.75f); drawCylinder(quadric_, 0.06f, 0.06f, 0.85f, 8); glPopMatrix();

    auto drawWheel = [&](float wx, float wy, float wz, float radius, float width) {
      glPushMatrix();
      glTranslatef(wx, wy, wz);
      glRotatef(90.0f, 0.0f, 1.0f, 0.0f);
      glTranslatef(0.0f, 0.0f, -width * 0.5f);
      setColorHex(0x1e293b);
      gluCylinder(quadric_, radius, radius, width, 16, 1);
      gluDisk(quadric_, 0.0, radius, 16, 1);
      glTranslatef(0.0f, 0.0f, width);
      gluDisk(quadric_, 0.0, radius, 16, 1);
      setColorHex(0xfacc15);
      gluDisk(quadric_, 0.0, radius * 0.45f, 12, 1);
      glPopMatrix();
    };
    drawWheel(-0.72f, 0.52f, -0.52f, 0.52f, 0.34f);
    drawWheel(0.72f, 0.52f, -0.52f, 0.52f, 0.34f);
    drawWheel(-0.66f, 0.34f, 0.82f, 0.34f, 0.24f);
    drawWheel(0.66f, 0.34f, 0.82f, 0.34f, 0.24f);

    glPopMatrix();
  }

  void drawCropPlots(const FarmSimulation& sim, const SelectedEntity& selected, const PickResult& hovered) {
    const auto& plots = sim.plots();
    float windScale = sim.weather() == WeatherMode::Rainy ? 2.2f
                    : (sim.weather() == WeatherMode::Cloudy ? 1.35f : 0.85f);
    const ColorRGB drySoil = hexToRgb(0xb88b67);
    const ColorRGB wetSoil = hexToRgb(0x5b3c24);

    for (int idx = 0; idx < 6 && idx < static_cast<int>(plots.size()); ++idx) {
      const PlotState& p = plots[idx];
      glPushMatrix();
      glTranslatef(kPlotCoords[idx][0], 0.0f, kPlotCoords[idx][1]);

      glEnable(GL_TEXTURE_2D);
      glBindTexture(GL_TEXTURE_2D, textures_.wood);
      setColorHex(0xffffff);
      glPushMatrix(); glTranslatef(0.0f, 0.12f, -1.85f); drawTexturedBox(3.86f, 0.24f, 0.16f); glPopMatrix();
      glPushMatrix(); glTranslatef(0.0f, 0.12f, 1.85f);  drawTexturedBox(3.86f, 0.24f, 0.16f); glPopMatrix();
      glPushMatrix(); glTranslatef(-1.85f, 0.12f, 0.0f); drawTexturedBox(0.16f, 0.24f, 3.68f); glPopMatrix();
      glPushMatrix(); glTranslatef(1.85f, 0.12f, 0.0f);  drawTexturedBox(0.16f, 0.24f, 3.68f); glPopMatrix();

      float wetFactor = clampf(p.moisture / 100.0f, 0.0f, 1.0f);
      ColorRGB soilTint = lerpColor(drySoil, wetSoil, wetFactor);
      glBindTexture(GL_TEXTURE_2D, textures_.soil);
      glColor3f(soilTint.r, soilTint.g, soilTint.b);
      glPushMatrix(); glTranslatef(0.0f, 0.13f, 0.0f); drawTexturedBox(3.56f, 0.18f, 3.56f, 2.0f, 2.0f); glPopMatrix();

      glBindTexture(GL_TEXTURE_2D, textures_.wood);
      setColorHex(0xffffff);
      glPushMatrix(); glTranslatef(-1.55f, 0.32f, 1.98f); drawTexturedBox(0.08f, 0.65f, 0.08f); glPopMatrix();

      glBindTexture(GL_TEXTURE_2D, textures_.plotSign[idx]);
      setColorHex(0xffffff);
      glPushMatrix();
      glTranslatef(-1.55f, 0.68f, 2.02f);
      glRotatef(-18.0f, 1.0f, 0.0f, 0.0f);
      drawTexturedBox(0.56f, 0.48f, 0.05f);
      glPopMatrix();
      glDisable(GL_TEXTURE_2D);

      bool isSel = selected.kind == SelectedEntity::Kind::Plot && selected.plotId == idx;
      bool isHov = hovered.hit && hovered.entity.kind == SelectedEntity::Kind::Plot && hovered.entity.plotId == idx;
      if (isSel || isHov) {
        glDisable(GL_LIGHTING);
        unsigned int colHex = isSel ? (p.stage == GrowthStage::Mature ? 0xfacc15 : 0x38bdf8) : 0x86efac;
        setColorHex(colHex);
        const float corners[8][3] = {
            {-1.72f, -2.02f, 0.0f}, {-2.02f, -1.72f, 90.0f},
            {1.72f, -2.02f, 0.0f},  {2.02f, -1.72f, 90.0f},
            {-1.72f, 2.02f, 0.0f},  {-2.02f, 1.72f, 90.0f},
            {1.72f, 2.02f, 0.0f},   {2.02f, 1.72f, 90.0f},
        };
        for (const auto& c : corners) {
          glPushMatrix();
          glTranslatef(c[0], 0.05f, c[1]);
          glRotatef(c[2], 0.0f, 1.0f, 0.0f);
          drawTexturedBox(0.65f, 0.06f, 0.08f);
          glPopMatrix();
        }
        glEnable(GL_LIGHTING);
      }

      const CropInfo* cropInfo = p.cropId.empty() ? nullptr : findCropById(p.cropId);
      if (cropInfo) {
        const float offsets[3] = {-1.05f, 0.0f, 1.05f};
        for (int r = 0; r < 3; ++r) {
          for (int c = 0; c < 3; ++c) {
            float ox = offsets[c] + (r % 2 == 0 ? 0.05f : -0.05f);
            float oz = offsets[r] + (c % 2 == 0 ? -0.05f : 0.05f);
            float phase = idx * 0.8f + r * 0.4f + c * 0.3f;
            glPushMatrix();
            glTranslatef(ox, 0.22f, oz);
            drawPlant(cropInfo, displayProgress_[idx], phase, windScale);
            glPopMatrix();
          }
        }
      }

      glPopMatrix();
    }
  }

  void drawPlant(const CropInfo* crop, float progress, float phaseOffset, float windScale) {
    if (!crop) return;

    bool isLowGround = (crop->archetype == CropArchetype::Root || crop->archetype == CropArchetype::Vine);
    float swayMult = isLowGround ? 0.35f : 1.0f;
    float swayDeg = std::sin(elapsed_ * 2.1f + phaseOffset) * 2.6f * windScale * swayMult * (0.2f + (progress / 100.0f) * 0.8f);
    glRotatef(swayDeg, 0.0f, 0.0f, 1.0f);

    if (progress < 25.0f) {
      float s = 0.7f + (progress / 25.0f) * 0.5f;
      glScalef(s, s * 0.6f, s);
      setColorHex(0x5c3c22);
      gluSphere(quadric_, 0.12, 8, 6);
      return;
    }

    if (progress < 60.0f) {
      float t = (progress - 25.0f) / 35.0f;
      float s = 0.55f + t * 0.65f;
      glScalef(s, s, s);
      setColorHex(0x65a30d);
      drawCylinder(quadric_, 0.025f, 0.018f, 0.24f, 6);
      glPushMatrix(); glTranslatef(-0.07f, 0.22f, 0.0f); glRotatef(20.0f, 0.0f, 0.0f, 1.0f); drawTexturedBox(0.14f, 0.03f, 0.06f); glPopMatrix();
      glPushMatrix(); glTranslatef(0.07f, 0.22f, 0.0f); glRotatef(-20.0f, 0.0f, 0.0f, 1.0f); drawTexturedBox(0.14f, 0.03f, 0.06f); glPopMatrix();
      return;
    }

    float growT = clampf((progress - 60.0f) / 40.0f, 0.0f, 1.0f);
    float scaleVal = 0.45f + growT * 0.6f;

    switch (crop->archetype) {
      case CropArchetype::Grain: {
        glScalef(0.85f + growT * 0.2f, scaleVal, 0.85f + growT * 0.2f);
        const float stalks[3][3] = {{-0.08f, -0.04f, 5.0f}, {0.08f, 0.05f, -4.5f}, {0.0f, -0.06f, 2.0f}};
        for (const auto& st : stalks) {
          glPushMatrix();
          glTranslatef(st[0], 0.0f, st[1]);
          glRotatef(st[2], 0.0f, 0.0f, 1.0f);
          setColorHex(0x3f8f29);
          drawCylinder(quadric_, 0.024f, 0.016f, 0.72f, 6);
          if (progress >= 78.0f) {
            float hs = (progress >= 99.5f) ? 1.0f : std::max(0.1f, (progress - 78.0f) / 22.0f);
            glTranslatef(0.0f, 0.74f, 0.0f);
            glScalef(hs, hs, hs);
            setColorHex(crop->accentHex);
            drawCylinder(quadric_, 0.045f, 0.025f, 0.22f, 6);
          }
          glPopMatrix();
        }
        break;
      }
      case CropArchetype::Tall: {
        glScalef(0.8f + growT * 0.25f, scaleVal, 0.8f + growT * 0.25f);
        setColorHex(0x3f8f29);
        drawCylinder(quadric_, 0.06f, 0.042f, 1.35f, 8);
        setColorHex(0x65a30d);
        const float lys[3] = {0.38f, 0.68f, 0.98f};
        for (int i = 0; i < 3; ++i) {
          float side = (i % 2 == 0) ? 1.0f : -1.0f;
          glPushMatrix();
          glTranslatef(side * 0.18f, lys[i], 0.0f);
          glRotatef(i * 60.0f, 0.0f, 1.0f, 0.0f);
          glRotatef(-side * 18.0f, 0.0f, 0.0f, 1.0f);
          drawTexturedBox(0.42f, 0.03f, 0.11f);
          glPopMatrix();
        }
        if (progress >= 80.0f) {
          float cs = (progress >= 99.5f) ? 1.0f : std::max(0.1f, (progress - 80.0f) / 20.0f);
          setColorHex(crop->accentHex);
          for (int c = 0; c < 2; ++c) {
            glPushMatrix();
            glTranslatef(c == 0 ? 0.08f : -0.08f, c == 0 ? 0.56f : 0.78f, 0.03f);
            glRotatef(c == 0 ? -24.0f : 24.0f, 0.0f, 0.0f, 1.0f);
            glScalef(cs, cs, cs);
            drawCylinder(quadric_, 0.055f, 0.035f, 0.2f, 8);
            glPopMatrix();
          }
          glPushMatrix(); glTranslatef(0.0f, 1.35f, 0.0f); glScalef(cs, cs, cs); drawCylinder(quadric_, 0.04f, 0.015f, 0.18f, 6); glPopMatrix();
        }
        break;
      }
      case CropArchetype::Bush: {
        float bs = 0.58f + growT * 0.52f;
        glScalef(bs, bs, bs);
        setColorHex(0x3f8f29);
        drawCylinder(quadric_, 0.045f, 0.03f, 0.45f, 6);
        glPushMatrix(); glTranslatef(0.0f, 0.48f, 0.0f); gluSphere(quadric_, 0.24, 10, 8); glPopMatrix();
        glPushMatrix(); glTranslatef(-0.14f, 0.36f, 0.1f); gluSphere(quadric_, 0.18, 8, 6); glPopMatrix();
        glPushMatrix(); glTranslatef(0.14f, 0.4f, -0.1f); gluSphere(quadric_, 0.19, 8, 6); glPopMatrix();
        if (progress >= 82.0f) {
          float fs = (progress >= 99.5f) ? 1.0f : std::max(0.1f, (progress - 82.0f) / 18.0f);
          setColorHex(crop->accentHex);
          const float fruits[4][3] = {{0.18f, 0.46f, 0.16f}, {-0.18f, 0.38f, 0.15f}, {0.05f, 0.56f, -0.18f}, {-0.12f, 0.52f, -0.1f}};
          for (const auto& f : fruits) {
            glPushMatrix(); glTranslatef(f[0], f[1], f[2]); glScalef(fs, fs, fs); gluSphere(quadric_, 0.075, 8, 6); glPopMatrix();
          }
        }
        break;
      }
      case CropArchetype::Bloom: {
        glScalef(0.8f + growT * 0.22f, scaleVal, 0.8f + growT * 0.22f);
        setColorHex(0x3f8f29);
        drawCylinder(quadric_, 0.048f, 0.032f, 1.25f, 8);
        setColorHex(0x65a30d);
        glPushMatrix(); glTranslatef(-0.14f, 0.45f, 0.0f); glRotatef(20.0f, 0, 0, 1); drawTexturedBox(0.3f, 0.03f, 0.16f); glPopMatrix();
        glPushMatrix(); glTranslatef(0.14f, 0.72f, 0.0f); glRotatef(-20.0f, 0, 0, 1); drawTexturedBox(0.3f, 0.03f, 0.16f); glPopMatrix();
        if (progress >= 75.0f) {
          float hs = (progress >= 99.5f) ? 1.0f : std::max(0.1f, (progress - 75.0f) / 25.0f);
          glPushMatrix();
          glTranslatef(0.0f, 1.26f, 0.05f);
          glRotatef(20.0f, 1.0f, 0.0f, 0.0f);
          glScalef(hs, hs, hs);
          setColorHex(0x422006);
          gluSphere(quadric_, 0.16, 10, 8);
          setColorHex(crop->accentHex);
          for (int p = 0; p < 12; ++p) {
            glPushMatrix();
            glRotatef(static_cast<float>(p) * 30.0f, 0.0f, 0.0f, 1.0f);
            glTranslatef(0.22f, 0.0f, 0.0f);
            drawTexturedBox(0.16f, 0.07f, 0.03f);
            glPopMatrix();
          }
          glPopMatrix();
        }
        break;
      }
      case CropArchetype::Root: {
        float rs = 0.6f + growT * 0.48f;
        glScalef(rs, rs, rs);
        for (int l = 0; l < 5; ++l) {
          setColorHex(l % 2 == 0 ? 0x3f8f29 : 0x65a30d);
          glPushMatrix();
          glRotatef(static_cast<float>(l) * 72.0f + 12.0f, 0.0f, 1.0f, 0.0f);
          glTranslatef(0.16f, 0.18f, 0.0f);
          glRotatef(24.0f, 0.0f, 0.0f, 1.0f);
          drawTexturedBox(0.28f, 0.03f, 0.13f);
          glPopMatrix();
        }
        if (progress >= 76.0f) {
          float cs = (progress >= 99.5f) ? 1.0f : std::max(0.1f, (progress - 76.0f) / 24.0f);
          glPushMatrix();
          glTranslatef(0.0f, 0.09f, 0.0f);
          glScalef(1.1f * cs, 0.72f * cs, 1.1f * cs);
          setColorHex(crop->accentHex);
          gluSphere(quadric_, 0.15, 10, 8);
          glPopMatrix();
        }
        break;
      }
      case CropArchetype::Vine: {
        float vs = 0.62f + growT * 0.46f;
        glScalef(vs, vs, vs);
        setColorHex(0x3f8f29);
        glPushMatrix(); glTranslatef(-0.12f, 0.08f, -0.08f); glScalef(1.3f, 0.42f, 1.1f); gluSphere(quadric_, 0.17, 8, 6); glPopMatrix();
        setColorHex(0x65a30d);
        glPushMatrix(); glTranslatef(0.14f, 0.07f, 0.1f); glScalef(1.3f, 0.42f, 1.1f); gluSphere(quadric_, 0.15, 8, 6); glPopMatrix();
        if (progress >= 78.0f) {
          float fs = (progress >= 99.5f) ? 1.0f : std::max(0.1f, (progress - 78.0f) / 22.0f);
          setColorHex(crop->accentHex);
          glPushMatrix(); glTranslatef(0.1f, 0.12f, -0.1f); glScalef(fs, fs, fs); gluSphere(quadric_, 0.125, 10, 8); glPopMatrix();
          glPushMatrix(); glTranslatef(-0.13f, 0.1f, 0.12f); glScalef(fs * 0.78f, fs * 0.78f, fs * 0.78f); gluSphere(quadric_, 0.125, 10, 8); glPopMatrix();
        }
        break;
      }
    }
  }

  void drawSprinklers(const FarmSimulation& sim, const SelectedEntity& selected, const PickResult& hovered) {
    bool spHigh = (selected.kind == SelectedEntity::Kind::Structure && selected.structureId == StructureId::Sprinkler) ||
                  (hovered.hit && hovered.entity.kind == SelectedEntity::Kind::Structure && hovered.entity.structureId == StructureId::Sprinkler);

    for (int i = 0; i < 2; ++i) {
      glPushMatrix();
      glTranslatef(kSprinklerCoords[i][0], 0.0f, kSprinklerCoords[i][1]);
      if (spHigh) drawSelectionRing(quadric_, 0.45f, 0.62f, 0x38bdf8);

      setColorHex(0x64748b);
      drawCylinder(quadric_, 0.2f, 0.16f, 0.16f, 10);
      drawCylinder(quadric_, 0.05f, 0.05f, 1.08f, 8);

      glPushMatrix();
      glTranslatef(0.0f, 1.1f, 0.0f);
      glRotatef((sprinklerAngle_ + i * 1.1f) * (180.0f / kPi), 0.0f, 1.0f, 0.0f);
      setColorHex(0xd97706);
      drawCylinder(quadric_, 0.08f, 0.08f, 0.12f, 8);
      glTranslatef(0.0f, 0.05f, 0.0f);
      drawTexturedBox(0.56f, 0.05f, 0.05f);
      glPopMatrix();

      glPopMatrix();
    }

    if (sim.irrigationOn()) {
      glDisable(GL_LIGHTING);
      glPointSize(4.5f);
      setColorHex(0xbae6fd, 0.9f);
      glBegin(GL_POINTS);
      for (const auto& d : waterDroplets_) {
        if (d.active && d.y > 0.05f) glVertex3f(d.x, d.y, d.z);
      }
      glEnd();
      glEnable(GL_LIGHTING);
    }
  }

  void drawClouds(WeatherMode weather) {
    unsigned int col = weather == WeatherMode::Rainy ? 0x64748b
                     : (weather == WeatherMode::Cloudy ? 0xcbd5e1 : 0xffffff);
    setColorHex(col, 0.9f);
    for (const auto& c : clouds_) {
      glPushMatrix();
      glTranslatef(c.x, c.y, c.z);
      glScalef(c.scale, c.scale * 0.6f, c.scale);
      gluSphere(quadric_, 1.2, 10, 8);
      glTranslatef(1.1f, -0.15f, 0.1f);
      gluSphere(quadric_, 0.95, 10, 8);
      glTranslatef(-2.1f, 0.0f, -0.1f);
      gluSphere(quadric_, 0.9, 10, 8);
      glPopMatrix();
    }
  }

  void drawRain(WeatherMode weather) {
    if (weather != WeatherMode::Rainy) return;
    glDisable(GL_LIGHTING);
    setColorHex(0xbae6fd, 0.6f);
    glBegin(GL_LINES);
    for (const auto& r : rainDrops_) {
      glVertex3f(r.x, r.y, r.z);
      glVertex3f(r.x - 0.1f, r.y - 0.55f, r.z);
    }
    glEnd();
    glEnable(GL_LIGHTING);
  }

  FarmTextures textures_;
  GLUquadric* quadric_ = nullptr;

  float elapsed_ = 0.0f;
  float windmillAngle_ = 0.0f;
  float sprinklerAngle_ = 0.0f;
  float tractorT_ = 0.08f;
  Vec3 tractorPos_{0.0f, 0.0f, 10.2f};
  float tractorYaw_ = 0.0f;
  float displayProgress_[6] = {0, 0, 0, 0, 0, 0};

  float camYaw_ = 0.56f;
  float camPitch_ = 0.52f;
  float camDist_ = 28.0f;
  Vec3 camTarget_{0.0f, 0.8f, 1.5f};

  float targetYaw_ = 0.56f;
  float targetPitch_ = 0.52f;
  float targetDist_ = 28.0f;
  Vec3 targetLook_{0.0f, 0.8f, 1.5f};
  bool presetTransition_ = false;
  CameraPreset activePreset_ = CameraPreset::Overview;

  std::vector<Vec3> tractorTrack_;
  std::vector<RainDrop> rainDrops_;
  std::vector<WaterDroplet> waterDroplets_;
  std::vector<CloudData> clouds_;

  mutable double lastModelview_[16] = {};
  mutable double lastProjection_[16] = {};
  mutable int lastViewport_[4] = {0, 0, 1, 1};
};

// ============================================================================
// 6. 2D OpenGL Control Deck & HUD (FreeGLUT Bitmap Fonts)
// ============================================================================

struct UIRect {
  float x = 0.0f, y = 0.0f, w = 0.0f, h = 0.0f;
  UIRect() {}
  UIRect(float x_, float y_, float w_, float h_) : x(x_), y(y_), w(w_), h(h_) {}
  bool contains(float px, float py) const {
    return px >= x && px <= x + w && py >= y && py <= y + h;
  }
};

std::string toLowerCopy(const std::string& s) {
  std::string out = s;
  for (char& ch : out) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  return out;
}

void* pickGlutFont(bool bold, bool mono) {
  if (mono) return GLUT_BITMAP_8_BY_13;
  if (bold) return GLUT_BITMAP_9_BY_15;
  return GLUT_BITMAP_HELVETICA_12;
}

class FarmUIHud {
 public:
  enum { kPanelWidth = 340 };

  void render(int winW, int winH,
              FarmSimulation& sim,
              FarmSceneRenderer& scene,
              SelectedEntity& selectedEntity,
              const PickResult& hoveredEntity,
              std::string& selectedCropId,
              bool& guideOpen,
              int mouseX, int mouseY) {
    targets_.clear();
    cropGridRect_ = UIRect();

    glViewport(0, 0, winW, winH);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(0.0, static_cast<double>(winW), static_cast<double>(winH), 0.0, -1.0, 1.0);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();

    glDisable(GL_DEPTH_TEST);
    glDisable(GL_LIGHTING);
    glDisable(GL_TEXTURE_2D);

    const float pw = static_cast<float>(std::min(static_cast<int>(kPanelWidth), winW));
    const float headerH = 54.0f;

    drawRect(0, 0, pw, static_cast<float>(winH), 0x020617, 1.0f);
    drawRect(pw - 1.0f, 0, 1.0f, static_cast<float>(winH), 0x1e293b, 1.0f);

    drawRect(0, 0, pw - 1.0f, headerH, 0x0f172a, 1.0f);
    drawRect(0, headerH - 1.0f, pw - 1.0f, 1.0f, 0x1e293b, 1.0f);
    drawText(12.0f, 22.0f, "Smart Farming 3D Simulator", 0xf8fafc, true);
    drawText(12.0f, 41.0f, "C++ & FreeGLUT OpenGL Deck", 0x94a3b8, false);

    UIRect guideBtn{pw - 114.0f, 13.0f, 52.0f, 28.0f};
    bool hoverGuide = guideBtn.contains(static_cast<float>(mouseX), static_cast<float>(mouseY));
    drawRect(guideBtn.x, guideBtn.y, guideBtn.w, guideBtn.h, hoverGuide ? 0x1e293b : 0x0f172a);
    drawBorder(guideBtn.x, guideBtn.y, guideBtn.w, guideBtn.h, 0x334155);
    drawText(guideBtn.x + 10.0f, guideBtn.y + 18.0f, "Guide", 0xfcd34d, false);
    addTarget(guideBtn, [&guideOpen]() { guideOpen = true; });

    UIRect resetBtn{pw - 56.0f, 13.0f, 44.0f, 28.0f};
    bool hoverReset = resetBtn.contains(static_cast<float>(mouseX), static_cast<float>(mouseY));
    drawRect(resetBtn.x, resetBtn.y, resetBtn.w, resetBtn.h, hoverReset ? 0x1e293b : 0x0f172a);
    drawBorder(resetBtn.x, resetBtn.y, resetBtn.w, resetBtn.h, 0x334155);
    drawText(resetBtn.x + 7.0f, resetBtn.y + 18.0f, "Reset", 0xe2e8f0, false);
    addTarget(resetBtn, [&sim, &scene, &selectedEntity]() {
      sim.reset();
      sim.saveToDisk();
      selectedEntity = {SelectedEntity::Kind::Plot, 0, StructureId::Farmhouse};
      scene.setCameraPreset(CameraPreset::Overview);
    });

    glEnable(GL_SCISSOR_TEST);
    setScissorTopDown(0, static_cast<int>(headerH), static_cast<int>(pw - 1), winH - static_cast<int>(headerH), winH);

    const float pad = 12.0f;
    const float cardW = pw - pad * 2.0f - 4.0f;
    float y = headerH + 10.0f - panelScroll_;

    auto drawButton = [&](UIRect r, const std::string& label, unsigned int bg, unsigned int border,
                          unsigned int fg, bool bold, bool mono, std::function<void()> fn) {
      bool hov = r.contains(static_cast<float>(mouseX), static_cast<float>(mouseY));
      drawRect(r.x, r.y, r.w, r.h, bg, hov ? 1.0f : 0.92f);
      if (hov) drawRect(r.x, r.y, r.w, r.h, 0xffffff, 0.08f);
      drawBorder(r.x, r.y, r.w, r.h, border);
      std::string fitted = fitText(label, r.w - 10.0f, bold, mono);
      float tw = measureText(fitted, bold, mono);
      drawText(r.x + std::max(5.0f, (r.w - tw) * 0.5f), r.y + r.h * 0.5f + 4.0f, fitted, fg, bold, mono);
      if (r.y + r.h > headerH && r.y < winH) {
        addTarget(r, std::move(fn));
      }
    };

    const auto& plots = sim.plots();
    const CropInfo* selectedCropInfo = findCropById(selectedCropId);
    if (!selectedCropInfo) {
      selectedCropInfo = &getAllCrops()[0];
      selectedCropId = selectedCropInfo->id;
    }

    // 1. Selected Plot / Farm Structure Details Card
    {
      const float cardX = pad;
      float innerY = y + 10.0f;
      if (selectedEntity.kind == SelectedEntity::Kind::Plot) {
        const PlotState& ap = plots[clampi(selectedEntity.plotId, 0, 5)];
        const CropInfo* cropMeta = ap.cropId.empty() ? nullptr : findCropById(ap.cropId);
        std::string desc = cropMeta ? cropMeta->description
                                    : "Cultivated soil plot ready for seeding. Pick a crop below or click Plant.";
        auto descLines = wrapText(desc, cardW - 20.0f);
        float cardH = 148.0f + static_cast<float>(descLines.size()) * 16.0f;

        drawRect(cardX, y, cardW, cardH, 0x0f172a);
        drawBorder(cardX, y, cardW, cardH, 0x10b981, 0.45f);
        drawText(cardX + 10.0f, innerY + 12.0f, "Selected Plot Details", 0x6ee7b7, false);
        std::string title = ap.name + " - " + (cropMeta ? cropMeta->label : "Fallow Soil");
        drawText(cardX + 10.0f, innerY + 30.0f, fitText(title, cardW - 20.0f, true), 0xf8fafc, true);

        float lineY = innerY + 48.0f;
        for (const auto& ln : descLines) {
          drawText(cardX + 10.0f, lineY, ln, 0xcbd5e1);
          lineY += 16.0f;
        }

        char stageBuf[64], moistBuf[64];
        std::snprintf(stageBuf, sizeof(stageBuf), "%s (%d%%)", growthStageLabel(ap.stage), static_cast<int>(ap.progress + 0.5f));
        std::snprintf(moistBuf, sizeof(moistBuf), "Moist %d%%", static_cast<int>(ap.moisture + 0.5f));
        drawText(cardX + 10.0f, lineY + 6.0f, stageBuf, ap.stage == GrowthStage::Mature ? 0xfcd34d : 0x6ee7b7, false, true);
        drawText(cardX + cardW - 88.0f, lineY + 6.0f, moistBuf, 0x7dd3fc, false, true);

        float barY = lineY + 14.0f;
        drawRect(cardX + 10.0f, barY, cardW - 20.0f, 6.0f, 0x1e293b);
        float fillW = (cardW - 20.0f) * clampf(ap.progress / 100.0f, 0.0f, 1.0f);
        if (fillW > 0.5f) {
          drawRect(cardX + 10.0f, barY, fillW, 6.0f, ap.stage == GrowthStage::Mature ? 0xfacc15 : 0x10b981);
        }

        float statY = barY + 14.0f;
        float colW = (cardW - 28.0f) / 3.0f;
        auto drawStat = [&](int idx, const char* lbl, const std::string& val, unsigned int vCol) {
          float sx = cardX + 10.0f + idx * (colW + 4.0f);
          drawRect(sx, statY, colW, 36.0f, 0x020617);
          drawBorder(sx, statY, colW, 36.0f, 0x1e293b);
          drawText(sx + 6.0f, statY + 13.0f, lbl, 0x94a3b8);
          drawText(sx + 6.0f, statY + 29.0f, val, vCol, false, true);
        };
        drawStat(0, "Est. Yield", cropMeta ? (std::to_string(cropMeta->yieldKg) + " kg") : "-", 0xf8fafc);
        drawStat(1, "Ideal Moist.", cropMeta ? (std::to_string(cropMeta->idealMoisture) + "%") : "50%+", 0x7dd3fc);
        drawStat(2, "Harvests", std::to_string(ap.harvestsCount), 0xfcd34d);

        float btnY = statY + 44.0f;
        int matureCount = sim.maturePlotCount();
        float mainBtnW = matureCount > 0 ? (cardW - 118.0f) : (cardW - 20.0f);
        int plotIdx = ap.id;
        if (ap.cropId.empty()) {
          drawButton({cardX + 10.0f, btnY, mainBtnW, 28.0f},
                     "Plant " + selectedCropInfo->label, 0x059669, 0x10b981, 0xffffff, false, false,
                     [&sim, plotIdx, selectedCropId]() {
                       sim.plantPlot(plotIdx, selectedCropId);
                       sim.saveToDisk();
                     });
        } else if (ap.stage == GrowthStage::Mature) {
          int yKg = cropMeta ? cropMeta->yieldKg : 35;
          drawButton({cardX + 10.0f, btnY, mainBtnW, 28.0f},
                     "Harvest (+" + std::to_string(yKg) + " kg)", 0xf59e0b, 0xfbbf24, 0x020617, false, false,
                     [&sim, plotIdx]() {
                       sim.harvestPlot(plotIdx);
                       sim.saveToDisk();
                     });
        } else {
          drawButton({cardX + 10.0f, btnY, mainBtnW, 28.0f},
                     "Clear Plot", 0x1e293b, 0x334155, 0xe2e8f0, false, false,
                     [&sim, plotIdx]() {
                       sim.clearPlot(plotIdx);
                       sim.saveToDisk();
                     });
        }

        if (matureCount > 0) {
          drawButton({cardX + 10.0f + mainBtnW + 6.0f, btnY, 92.0f, 28.0f},
                     "Harvest All (" + std::to_string(matureCount) + ")", 0x78350f, 0xd97706, 0xfde68a, false, false,
                     [&sim]() {
                       sim.harvestAllMature();
                       sim.saveToDisk();
                     });
        }
        y += cardH + 10.0f;
      } else {
        const StructureInfo& sInfo = getStructureInfo(selectedEntity.structureId);
        auto descLines = wrapText(sInfo.description, cardW - 20.0f);
        float cardH = 132.0f + static_cast<float>(descLines.size()) * 16.0f;

        drawRect(cardX, y, cardW, cardH, 0x0f172a);
        drawBorder(cardX, y, cardW, cardH, 0x38bdf8, 0.45f);
        drawText(cardX + 10.0f, innerY + 12.0f, sInfo.category, 0x7dd3fc, false);
        drawText(cardX + 10.0f, innerY + 30.0f, fitText(sInfo.title, cardW - 96.0f, true), 0xf8fafc, true);

        CameraPreset focusP = sInfo.focusPreset;
        drawButton({cardX + cardW - 82.0f, innerY + 6.0f, 72.0f, 24.0f},
                   "Focus View", 0x1e293b, 0x334155, 0x7dd3fc, false, false,
                   [&scene, focusP]() { scene.setCameraPreset(focusP); });

        float lineY = innerY + 48.0f;
        for (const auto& ln : descLines) {
          drawText(cardX + 10.0f, lineY, ln, 0xcbd5e1);
          lineY += 16.0f;
        }

        float statY = lineY + 8.0f;
        float colW = (cardW - 28.0f) / 3.0f;
        auto drawStat = [&](int idx, const char* lbl, const std::string& val, unsigned int vCol) {
          float sx = cardX + 10.0f + idx * (colW + 4.0f);
          drawRect(sx, statY, colW, 36.0f, 0x020617);
          drawBorder(sx, statY, colW, 36.0f, 0x1e293b);
          drawText(sx + 6.0f, statY + 13.0f, lbl, 0x94a3b8);
          drawText(sx + 6.0f, statY + 29.0f, val, vCol, false, true);
        };

        float btnY = statY + 44.0f;
        if (sInfo.id == StructureId::Barn || sInfo.id == StructureId::Farmhouse) {
          drawStat(0, "Planted", std::to_string(sim.activePlotCount()) + "/6", 0x6ee7b7);
          drawStat(1, "Yield Stored", std::to_string(sim.stats().totalYieldKg) + " kg", 0xfcd34d);
          drawStat(2, "Ready", std::to_string(sim.maturePlotCount()), 0xf8fafc);
          if (sim.maturePlotCount() > 0) {
            drawButton({cardX + 10.0f, btnY, cardW - 20.0f, 26.0f},
                       "Harvest All Ready (" + std::to_string(sim.maturePlotCount()) + ")",
                       0xf59e0b, 0xfbbf24, 0x020617, false, false,
                       [&sim]() { sim.harvestAllMature(); sim.saveToDisk(); });
          } else {
            drawButton({cardX + 10.0f, btnY, cardW - 20.0f, 26.0f},
                       "Return to Farm Overview", 0x1e293b, 0x334155, 0xe2e8f0, false, false,
                       [&scene]() { scene.setCameraPreset(CameraPreset::Overview); });
          }
        } else if (sInfo.id == StructureId::Windmill) {
          const char* wSpeed = sim.weather() == WeatherMode::Rainy ? "2.2x Gusts"
                             : (sim.weather() == WeatherMode::Cloudy ? "1.35x Breeze" : "0.85x Light");
          drawStat(0, "Weather", weatherModeLabel(sim.weather()), 0xf8fafc);
          drawStat(1, "Rotor Wind", wSpeed, 0x7dd3fc);
          drawStat(2, "Speed", std::to_string(sim.simSpeed()) + "x", 0x6ee7b7);
          float wbW = (cardW - 28.0f) / 3.0f;
          const WeatherMode modes[3] = {WeatherMode::Sunny, WeatherMode::Cloudy, WeatherMode::Rainy};
          for (int m = 0; m < 3; ++m) {
            bool act = sim.weather() == modes[m];
            WeatherMode wm = modes[m];
            drawButton({cardX + 10.0f + m * (wbW + 4.0f), btnY, wbW, 26.0f},
                       weatherModeLabel(modes[m]), act ? 0x0284c7 : 0x020617, act ? 0x38bdf8 : 0x334155,
                       0xffffff, false, false, [&sim, wm]() { sim.setWeather(wm); sim.saveToDisk(); });
          }
        } else if (sInfo.id == StructureId::Tractor) {
          drawStat(0, "Engine", sim.tractorRunning() ? "Running" : "Parked", sim.tractorRunning() ? 0x6ee7b7 : 0xcbd5e1);
          drawStat(1, "Speed", std::to_string(sim.simSpeed()) + "x", 0xf8fafc);
          drawStat(2, "Route", "Loop", 0x7dd3fc);
          drawButton({cardX + 10.0f, btnY, cardW - 20.0f, 26.0f},
                     sim.tractorRunning() ? "Pause Tractor" : "Start Tractor",
                     sim.tractorRunning() ? 0x1e293b : 0x059669, 0x334155, 0xffffff, false, false,
                     [&sim]() { sim.toggleTractor(); sim.saveToDisk(); });
        } else {
          drawStat(0, "Flow", sim.irrigationOn() ? "Active" : "Standby", 0x7dd3fc);
          drawStat(1, "Avg Moist.", std::to_string(sim.averageMoisture()) + "%", 0x7dd3fc);
          drawStat(2, "Water Used", std::to_string(static_cast<int>(sim.stats().waterUsedLiters)) + " L", 0xf8fafc);
          drawButton({cardX + 10.0f, btnY, cardW - 20.0f, 26.0f},
                     sim.irrigationOn() ? "Turn Sprinklers OFF" : "Turn Sprinklers ON",
                     sim.irrigationOn() ? 0x0284c7 : 0x1e293b, 0x38bdf8, 0xffffff, false, false,
                     [&sim]() { sim.toggleIrrigation(); sim.saveToDisk(); });
        }
        y += cardH + 10.0f;
      }
    }

    // 2. Farm Status Card
    {
      const float cardH = 112.0f;
      drawRect(pad, y, cardW, cardH, 0x0f172a);
      drawBorder(pad, y, cardW, cardH, 0x1e293b);
      drawText(pad + 10.0f, y + 20.0f, "Farm Status", 0xe2e8f0, true);

      std::string plantedTxt = std::to_string(sim.activePlotCount()) + "/6 planted";
      if (sim.maturePlotCount() > 0) plantedTxt += " - " + std::to_string(sim.maturePlotCount()) + " ready";
      drawText(pad + cardW - measureText(plantedTxt, false, true) - 10.0f, y + 20.0f, plantedTxt, 0x94a3b8, false, true);

      float boxW = (cardW - 26.0f) * 0.5f;
      auto drawCell = [&](int col, int row, const char* lbl, const std::string& val, unsigned int vCol) {
        float cx = pad + 10.0f + col * (boxW + 6.0f);
        float cy = y + 30.0f + row * 38.0f;
        drawRect(cx, cy, boxW, 33.0f, 0x020617);
        drawBorder(cx, cy, boxW, 33.0f, 0x1e293b);
        drawText(cx + 8.0f, cy + 13.0f, lbl, 0x94a3b8);
        drawText(cx + 8.0f, cy + 27.0f, val, vCol, false, true);
      };
      drawCell(0, 0, "Soil Moisture", std::to_string(sim.averageMoisture()) + "%", 0x7dd3fc);
      drawCell(1, 0, "Weather", weatherModeLabel(sim.weather()), 0xf8fafc);
      drawCell(0, 1, "Water Used", std::to_string(static_cast<int>(sim.stats().waterUsedLiters)) + " L", 0xe2e8f0);
      drawCell(1, 1, "Harvested",
               std::to_string(sim.stats().totalHarvests) + " (" + std::to_string(sim.stats().totalYieldKg) + " kg)",
               0xfcd34d);
      y += cardH + 10.0f;
    }

    // 3. Plots & 3D Farm Items Inspector
    {
      const float cardH = 228.0f;
      drawRect(pad, y, cardW, cardH, 0x0f172a);
      drawBorder(pad, y, cardW, cardH, 0x1e293b);
      drawText(pad + 10.0f, y + 20.0f, "Plots & 3D Farm Items", 0xe2e8f0, true);

      float pColW = (cardW - 32.0f) / 3.0f;
      for (int i = 0; i < 6; ++i) {
        int r = i / 3;
        int c = i % 3;
        UIRect pr{pad + 10.0f + c * (pColW + 6.0f), y + 28.0f + r * 42.0f, pColW, 36.0f};
        bool sel = selectedEntity.kind == SelectedEntity::Kind::Plot && selectedEntity.plotId == i;
        bool mat = plots[i].stage == GrowthStage::Mature;
        drawRect(pr.x, pr.y, pr.w, pr.h, sel ? 0x064e3b : (mat ? 0x451a03 : 0x020617));
        drawBorder(pr.x, pr.y, pr.w, pr.h, sel ? 0x10b981 : (mat ? 0xd97706 : 0x1e293b));
        drawText(pr.x + 6.0f, pr.y + 14.0f, "Plot " + std::to_string(i + 1) + (mat ? " *" : ""), 0xf8fafc, false, true);

        const CropInfo* cm = plots[i].cropId.empty() ? nullptr : findCropById(plots[i].cropId);
        std::string sub = cm ? (cm->label + " " + std::to_string(static_cast<int>(plots[i].progress)) + "%") : "Empty";
        drawText(pr.x + 6.0f, pr.y + 29.0f, fitText(sub, pr.w - 10.0f), 0x94a3b8);

        if (pr.y + pr.h > headerH && pr.y < winH) {
          addTarget(pr, [&selectedEntity, i]() {
            selectedEntity = {SelectedEntity::Kind::Plot, i, StructureId::Farmhouse};
          });
        }
      }

      drawText(pad + 10.0f, y + 122.0f, "Farm Structures", 0x94a3b8);
      float sColW = (cardW - 26.0f) * 0.5f;
      const StructureId sIds[7] = {
          StructureId::Farmhouse, StructureId::Barn, StructureId::Pond, StructureId::WaterTower,
          StructureId::Windmill, StructureId::Tractor, StructureId::Sprinkler,
      };
      for (int i = 0; i < 7; ++i) {
        int r = i / 2;
        int c = i % 2;
        const StructureInfo& info = getStructureInfo(sIds[i]);
        UIRect sr{pad + 10.0f + c * (sColW + 6.0f), y + 130.0f + r * 24.0f, sColW, 20.0f};
        bool act = selectedEntity.kind == SelectedEntity::Kind::Structure && selectedEntity.structureId == sIds[i];
        StructureId sid = sIds[i];
        drawButton(sr, info.shortLabel, act ? 0x0369a1 : 0x020617, act ? 0x38bdf8 : 0x1e293b,
                   act ? 0xffffff : 0xcbd5e1, false, false, [&selectedEntity, sid]() {
                     selectedEntity = {SelectedEntity::Kind::Structure, 0, sid};
                   });
      }
      y += cardH + 10.0f;
    }

    // 4. Crop Selection (105 Varieties - Rice First)
    {
      const auto& allCrops = getAllCrops();
      std::string q = toLowerCopy(cropSearch_);
      std::vector<const CropInfo*> filtered;
      for (const auto& c : allCrops) {
        if (cropCategory_ != CropCategory::All && c.category != cropCategory_) continue;
        if (!q.empty()) {
          if (toLowerCopy(c.label).find(q) == std::string::npos &&
              toLowerCopy(c.id).find(q) == std::string::npos &&
              toLowerCopy(cropCategoryName(c.category)).find(q) == std::string::npos) {
            continue;
          }
        }
        filtered.push_back(&c);
      }

      const CropCategory cats[8] = {
          CropCategory::All, CropCategory::Grains, CropCategory::Vegetables, CropCategory::Fruits,
          CropCategory::Legumes, CropCategory::CashCrops, CropCategory::HerbsSpices, CropCategory::Forage,
      };
      const float listH = 196.0f;
      float pickerH = cropToAssignId_.empty() ? 0.0f : 114.0f;
      float cardH = 148.0f + listH + pickerH;

      drawRect(pad, y, cardW, cardH, 0x0f172a);
      drawBorder(pad, y, cardW, cardH, 0x1e293b);
      drawText(pad + 10.0f, y + 20.0f, "Crop Selection (" + std::to_string(allCrops.size()) + ")", 0xe2e8f0, true);

      std::string selSummary = selectedCropInfo->label + " " + std::to_string(selectedCropInfo->yieldKg) + "kg";
      std::string fitSummary = fitText(selSummary, cardW - 160.0f, false, true);
      drawText(pad + cardW - measureText(fitSummary, false, true) - 10.0f, y + 20.0f, fitSummary, 0x94a3b8, false, true);

      UIRect searchBox{pad + 10.0f, y + 30.0f, cardW - 20.0f, 24.0f};
      drawRect(searchBox.x, searchBox.y, searchBox.w, searchBox.h, 0x020617);
      drawBorder(searchBox.x, searchBox.y, searchBox.w, searchBox.h, searchFocused_ ? 0x10b981 : 0x334155);
      std::string searchLabel = cropSearch_.empty()
          ? (searchFocused_ ? "|" : "Search 105 crops (click & type)...")
          : (cropSearch_ + (searchFocused_ ? "|" : ""));
      drawText(searchBox.x + 8.0f, searchBox.y + 16.0f,
               fitText(searchLabel, searchBox.w - 34.0f),
               cropSearch_.empty() ? 0x64748b : 0xf8fafc);
      if (searchBox.y + searchBox.h > headerH && searchBox.y < winH) {
        addTarget(searchBox, [this]() { searchFocused_ = true; });
      }
      if (!cropSearch_.empty()) {
        UIRect clearSearch{searchBox.x + searchBox.w - 22.0f, searchBox.y + 2.0f, 20.0f, 20.0f};
        drawButton(clearSearch, "X", 0x1e293b, 0x334155, 0xf8fafc, false, false, [this]() {
          cropSearch_.clear();
          cropScroll_ = 0.0f;
        });
      }

      float catW = (cardW - 32.0f) / 4.0f;
      for (int i = 0; i < 8; ++i) {
        int r = i / 4;
        int c = i % 4;
        UIRect cr{pad + 10.0f + c * (catW + 4.0f), y + 60.0f + r * 24.0f, catW, 20.0f};
        bool act = (cropCategory_ == cats[i]);
        CropCategory cat = cats[i];
        drawButton(cr, cropCategoryName(cats[i]), act ? 0x065f46 : 0x020617, act ? 0x10b981 : 0x1e293b,
                   act ? 0xa7f3d0 : 0x94a3b8, false, false, [this, cat]() {
                     cropCategory_ = cat;
                     cropScroll_ = 0.0f;
                   });
      }

      drawText(pad + 10.0f, y + 122.0f,
               "Showing " + std::to_string(filtered.size()) + " of " + std::to_string(allCrops.size()),
               0x94a3b8, false, true);
      drawText(pad + cardW - 108.0f, y + 122.0f,
               "Ideal " + std::to_string(selectedCropInfo->idealMoisture) + "%",
               0x7dd3fc, false, true);

      cropGridRect_ = {pad + 10.0f, y + 128.0f, cardW - 20.0f, listH};
      drawRect(cropGridRect_.x, cropGridRect_.y, cropGridRect_.w, cropGridRect_.h, 0x020617);
      drawBorder(cropGridRect_.x, cropGridRect_.y, cropGridRect_.w, cropGridRect_.h, 0x1e293b);

      int rows = (static_cast<int>(filtered.size()) + 1) / 2;
      float rowStep = 28.0f;
      float contentH = static_cast<float>(rows) * rowStep + 8.0f;
      maxCropScroll_ = std::max(0.0f, contentH - listH);
      cropScroll_ = clampf(cropScroll_, 0.0f, maxCropScroll_);

      int clipTop = static_cast<int>(std::max(headerH, cropGridRect_.y + 1.0f));
      int clipBot = static_cast<int>(std::min(static_cast<float>(winH), cropGridRect_.y + cropGridRect_.h - 1.0f));
      if (clipBot > clipTop) {
        setScissorTopDown(static_cast<int>(cropGridRect_.x + 1.0f), clipTop,
                          static_cast<int>(cropGridRect_.w - 2.0f), clipBot - clipTop, winH);

        if (filtered.empty()) {
          drawText(cropGridRect_.x + 14.0f, cropGridRect_.y + 34.0f, "No crops match search.", 0x94a3b8);
        } else {
          float itemW = (cropGridRect_.w - 18.0f) * 0.5f;
          for (int idx = 0; idx < static_cast<int>(filtered.size()); ++idx) {
            const CropInfo* cInfo = filtered[idx];
            int r = idx / 2;
            int c = idx % 2;
            float bx = cropGridRect_.x + 5.0f + c * (itemW + 6.0f);
            float by = cropGridRect_.y + 5.0f + r * rowStep - cropScroll_;
            if (by + 24.0f < clipTop || by > clipBot) continue;

            UIRect br{bx, by, itemW, 24.0f};
            bool active = (selectedCropId == cInfo->id);
            drawRect(br.x, br.y, br.w, br.h, active ? 0x059669 : 0x0f172a);
            drawBorder(br.x, br.y, br.w, br.h, active ? 0x34d399 : 0x1e293b);
            drawRect(br.x + 6.0f, br.y + 8.0f, 8.0f, 8.0f, cInfo->accentHex);

            std::string yieldStr = std::to_string(cInfo->yieldKg) + "kg";
            float yw = measureText(yieldStr, false, true);
            drawText(br.x + br.w - yw - 4.0f, br.y + 16.0f, yieldStr, 0xcbd5e1, false, true);
            drawText(br.x + 18.0f, br.y + 16.0f, fitText(cInfo->label, br.w - yw - 24.0f, false),
                     active ? 0xffffff : 0xe2e8f0, false);

            if (br.y >= clipTop && br.y + br.h <= clipBot) {
              std::string cid = cInfo->id;
              addTarget(br, [this, &selectedCropId, cid]() {
                selectedCropId = cid;
                cropToAssignId_ = (cropToAssignId_ == cid) ? "" : cid;
              });
            }
          }
        }
        setScissorTopDown(0, static_cast<int>(headerH), static_cast<int>(pw - 1), winH - static_cast<int>(headerH), winH);
      }

      if (!cropToAssignId_.empty()) {
        const CropInfo* assignCrop = findCropById(cropToAssignId_);
        float pkY = cropGridRect_.y + listH + 8.0f;
        drawRect(pad + 10.0f, pkY, cardW - 20.0f, 102.0f, 0x020617);
        drawBorder(pad + 10.0f, pkY, cardW - 20.0f, 102.0f, 0x10b981, 0.55f);
        drawText(pad + 18.0f, pkY + 18.0f,
                 fitText("Plant " + (assignCrop ? assignCrop->label : cropToAssignId_) + " in plot:", cardW - 60.0f, false),
                 0x6ee7b7, false);
        drawButton({pad + cardW - 34.0f, pkY + 4.0f, 20.0f, 20.0f}, "X", 0x1e293b, 0x334155, 0xcbd5e1, false, false,
                   [this]() { cropToAssignId_.clear(); });

        float pbW = (cardW - 44.0f) / 3.0f;
        for (int i = 0; i < 6; ++i) {
          int r = i / 3;
          int c = i % 3;
          bool isEmpty = plots[i].cropId.empty();
          UIRect pb{pad + 16.0f + c * (pbW + 4.0f), pkY + 28.0f + r * 24.0f, pbW, 20.0f};
          std::string lbl = "#" + std::to_string(i + 1) + (isEmpty ? " Empty" : " Swap");
          drawButton(pb, lbl, isEmpty ? 0x065f46 : 0x0f172a, isEmpty ? 0x10b981 : 0x334155,
                     0xffffff, false, true, [this, &sim, &selectedEntity, i]() {
                       selectedEntity = {SelectedEntity::Kind::Plot, i, StructureId::Farmhouse};
                       sim.plantPlot(i, cropToAssignId_);
                       sim.saveToDisk();
                       cropToAssignId_.clear();
                     });
        }
        int empties = sim.emptyPlotCount();
        if (empties > 0) {
          drawButton({pad + 16.0f, pkY + 76.0f, cardW - 32.0f, 20.0f},
                     "Plant All Empty Plots (" + std::to_string(empties) + ")",
                     0x059669, 0x10b981, 0xffffff, false, false, [this, &sim]() {
                       sim.plantEmptyPlots(cropToAssignId_);
                       sim.saveToDisk();
                       cropToAssignId_.clear();
                     });
        }
      }
      y += cardH + 10.0f;
    }

    // 5. Irrigation & Operations
    {
      const float cardH = 96.0f;
      drawRect(pad, y, cardW, cardH, 0x0f172a);
      drawBorder(pad, y, cardW, cardH, 0x1e293b);
      drawText(pad + 10.0f, y + 20.0f, "Irrigation & Operations", 0xe2e8f0, true);
      drawText(pad + cardW - 56.0f, y + 20.0f,
               sim.simRunning() ? (std::to_string(sim.simSpeed()) + "x") : "Paused",
               0x94a3b8, false, true);

      float halfW = (cardW - 26.0f) * 0.5f;
      drawButton({pad + 10.0f, y + 28.0f, halfW, 26.0f},
                 sim.irrigationOn() ? "Sprinkler ON" : "Sprinkler OFF",
                 sim.irrigationOn() ? 0x0284c7 : 0x020617, sim.irrigationOn() ? 0x38bdf8 : 0x334155,
                 0xffffff, false, false, [&sim]() { sim.toggleIrrigation(); sim.saveToDisk(); });
      drawButton({pad + 16.0f + halfW, y + 28.0f, halfW, 26.0f},
                 sim.tractorRunning() ? "Tractor ON" : "Tractor OFF",
                 sim.tractorRunning() ? 0x065f46 : 0x020617, sim.tractorRunning() ? 0x10b981 : 0x334155,
                 0xffffff, false, false, [&sim]() { sim.toggleTractor(); sim.saveToDisk(); });

      drawButton({pad + 10.0f, y + 60.0f, cardW - 122.0f, 26.0f},
                 sim.simRunning() ? "Pause Growth" : "Start Growth",
                 sim.simRunning() ? 0x1e293b : 0x059669, 0x334155,
                 sim.simRunning() ? 0x6ee7b7 : 0xffffff, false, false,
                 [&sim]() { sim.toggleSimRunning(); sim.saveToDisk(); });

      const int speeds[3] = {1, 2, 5};
      for (int i = 0; i < 3; ++i) {
        bool act = sim.simSpeed() == speeds[i];
        int spd = speeds[i];
        drawButton({pad + cardW - 106.0f + i * 32.0f, y + 60.0f, 30.0f, 26.0f},
                   std::to_string(spd) + "x", act ? 0x334155 : 0x020617, 0x1e293b,
                   act ? 0xffffff : 0x94a3b8, false, true,
                   [&sim, spd]() { sim.setSimSpeed(spd); sim.saveToDisk(); });
      }
      y += cardH + 10.0f;
    }

    // 6. Weather Conditions
    {
      const float cardH = 66.0f;
      drawRect(pad, y, cardW, cardH, 0x0f172a);
      drawBorder(pad, y, cardW, cardH, 0x1e293b);
      drawText(pad + 10.0f, y + 20.0f, "Weather Conditions", 0xe2e8f0, true);

      float wW = (cardW - 28.0f) / 3.0f;
      const WeatherMode modes[3] = {WeatherMode::Sunny, WeatherMode::Cloudy, WeatherMode::Rainy};
      const unsigned int cols[3] = {0xf59e0b, 0x475569, 0x0284c7};
      for (int i = 0; i < 3; ++i) {
        bool act = sim.weather() == modes[i];
        WeatherMode wm = modes[i];
        drawButton({pad + 10.0f + i * (wW + 4.0f), y + 30.0f, wW, 26.0f},
                   weatherModeLabel(modes[i]), act ? cols[i] : 0x020617, act ? cols[i] : 0x334155,
                   (act && i == 0) ? 0x020617 : 0xf8fafc, false, false,
                   [&sim, wm]() { sim.setWeather(wm); sim.saveToDisk(); });
      }
      y += cardH + 10.0f;
    }

    // 7. Camera & Views
    {
      const float cardH = 120.0f;
      drawRect(pad, y, cardW, cardH, 0x0f172a);
      drawBorder(pad, y, cardW, cardH, 0x1e293b);
      drawText(pad + 10.0f, y + 20.0f, "Camera & Views", 0xe2e8f0, true);

      float halfW = (cardW - 26.0f) * 0.5f;
      const struct { CameraPreset p; const char* lbl; } presets[4] = {
          {CameraPreset::Overview, "Farm Overview"},
          {CameraPreset::Fields, "Crop Plots"},
          {CameraPreset::Farmhouse, "Farmhouse"},
          {CameraPreset::Tractor, "Follow Tractor"},
      };
      for (int i = 0; i < 4; ++i) {
        int r = i / 2;
        int c = i % 2;
        bool act = scene.activeCameraPreset() == presets[i].p;
        CameraPreset pr = presets[i].p;
        drawButton({pad + 10.0f + c * (halfW + 6.0f), y + 28.0f + r * 28.0f, halfW, 24.0f},
                   presets[i].lbl, act ? 0x0284c7 : 0x020617, act ? 0x38bdf8 : 0x1e293b,
                   0xffffff, false, false, [&scene, pr]() { scene.setCameraPreset(pr); });
      }

      float qW = (cardW - 32.0f) / 4.0f;
      drawButton({pad + 10.0f + 0 * (qW + 4.0f), y + 86.0f, qW, 24.0f}, "Rot -", 0x020617, 0x334155, 0xe2e8f0, false, false,
                 [&scene]() { scene.orbitBy(-0.35f, 0.0f); });
      drawButton({pad + 10.0f + 1 * (qW + 4.0f), y + 86.0f, qW, 24.0f}, "Rot +", 0x020617, 0x334155, 0xe2e8f0, false, false,
                 [&scene]() { scene.orbitBy(0.35f, 0.0f); });
      drawButton({pad + 10.0f + 2 * (qW + 4.0f), y + 86.0f, qW, 24.0f}, "Zoom +", 0x020617, 0x334155, 0xe2e8f0, false, false,
                 [&scene]() { scene.zoomBy(0.82f); });
      drawButton({pad + 10.0f + 3 * (qW + 4.0f), y + 86.0f, qW, 24.0f}, "Zoom -", 0x020617, 0x334155, 0xe2e8f0, false, false,
                 [&scene]() { scene.zoomBy(1.22f); });
      y += cardH + 10.0f;
    }

    // 8. Recent Activity
    {
      const auto& log = sim.activityLog();
      int showCount = std::min(5, static_cast<int>(log.size()));
      float cardH = 38.0f + static_cast<float>(std::max(1, showCount)) * 28.0f;
      drawRect(pad, y, cardW, cardH, 0x0f172a);
      drawBorder(pad, y, cardW, cardH, 0x1e293b);
      drawText(pad + 10.0f, y + 20.0f, "Recent Activity", 0xe2e8f0, true);
      drawText(pad + cardW - 68.0f, y + 20.0f, std::to_string(log.size()) + " saved", 0x94a3b8, false, true);

      if (showCount == 0) {
        drawText(pad + 10.0f, y + 44.0f, "Plant or harvest crops to record history.", 0x94a3b8);
      } else {
        for (int i = 0; i < showCount; ++i) {
          float ly = y + 30.0f + i * 28.0f;
          drawRect(pad + 10.0f, ly, cardW - 20.0f, 24.0f, 0x020617);
          drawBorder(pad + 10.0f, ly, cardW - 20.0f, 24.0f, 0x1e293b);
          drawText(pad + 16.0f, ly + 16.0f, fitText(log[i].message, cardW - 96.0f), 0xe2e8f0);
          drawText(pad + cardW - 76.0f, ly + 16.0f, log[i].timestamp, 0x94a3b8, false, true);
        }
      }
      y += cardH + 14.0f;
    }

    float totalContentH = (y + panelScroll_) - (headerH + 10.0f);
    maxPanelScroll_ = std::max(0.0f, totalContentH - (static_cast<float>(winH) - headerH - 10.0f));
    panelScroll_ = clampf(panelScroll_, 0.0f, maxPanelScroll_);

    glDisable(GL_SCISSOR_TEST);

    drawHoverBanner(winW, sim, hoveredEntity);
    if (guideOpen) {
      drawGuideModal(winW, winH, guideOpen);
    }
  }

  bool handleMouseDown(int x, int y, bool& guideOpen) {
    if (!guideOpen && x >= kPanelWidth) {
      searchFocused_ = false;
      return false;
    }
    searchFocused_ = false;
    for (auto it = targets_.rbegin(); it != targets_.rend(); ++it) {
      if (it->rect.contains(static_cast<float>(x), static_cast<float>(y))) {
        it->action();
        return true;
      }
    }
    return guideOpen || x < kPanelWidth;
  }

  void handleMouseWheel(int x, int y, int deltaSteps) {
    float amount = static_cast<float>(deltaSteps) * 32.0f;
    if (cropGridRect_.contains(static_cast<float>(x), static_cast<float>(y))) {
      cropScroll_ = clampf(cropScroll_ - amount, 0.0f, maxCropScroll_);
    } else if (x < kPanelWidth) {
      panelScroll_ = clampf(panelScroll_ - amount, 0.0f, maxPanelScroll_);
    }
  }

  bool handleKeyboard(unsigned char key) {
    if (!searchFocused_) return false;
    if (key == 8 || key == 127) {
      if (!cropSearch_.empty()) {
        cropSearch_.pop_back();
        cropScroll_ = 0.0f;
      }
      return true;
    }
    if (key == 27) {
      searchFocused_ = false;
      return true;
    }
    if (key >= 32 && key < 127) {
      cropSearch_.push_back(static_cast<char>(key));
      cropScroll_ = 0.0f;
      return true;
    }
    return false;
  }

 private:
  struct ClickTarget {
    UIRect rect;
    std::function<void()> action;
  };

  void addTarget(const UIRect& r, std::function<void()> fn) {
    targets_.push_back({r, std::move(fn)});
  }

  void setScissorTopDown(int x, int yTop, int w, int h, int winH) const {
    int sy = std::max(0, winH - (yTop + h));
    glScissor(std::max(0, x), sy, std::max(1, w), std::max(1, h));
  }

  void drawRect(float x, float y, float w, float h, unsigned int hex, float alpha = 1.0f) const {
    ColorRGB c = hexToRgb(hex);
    glColor4f(c.r, c.g, c.b, alpha);
    glBegin(GL_QUADS);
    glVertex2f(x, y); glVertex2f(x + w, y); glVertex2f(x + w, y + h); glVertex2f(x, y + h);
    glEnd();
  }

  void drawBorder(float x, float y, float w, float h, unsigned int hex, float alpha = 1.0f, float lineW = 1.0f) const {
    ColorRGB c = hexToRgb(hex);
    glLineWidth(lineW);
    glColor4f(c.r, c.g, c.b, alpha);
    glBegin(GL_LINE_LOOP);
    glVertex2f(x + 0.5f, y + 0.5f);
    glVertex2f(x + w - 0.5f, y + 0.5f);
    glVertex2f(x + w - 0.5f, y + h - 0.5f);
    glVertex2f(x + 0.5f, y + h - 0.5f);
    glEnd();
  }

  float measureText(const std::string& text, bool bold = false, bool mono = false) const {
    void* font = pickGlutFont(bold, mono);
    return static_cast<float>(glutBitmapLength(font, reinterpret_cast<const unsigned char*>(text.c_str())));
  }

  std::string fitText(const std::string& text, float maxWidth, bool bold = false, bool mono = false) const {
    if (maxWidth <= 8.0f) return "";
    if (measureText(text, bold, mono) <= maxWidth) return text;
    std::string out = text;
    while (!out.empty() && measureText(out + "...", bold, mono) > maxWidth) out.pop_back();
    return out.empty() ? "" : (out + "...");
  }

  std::vector<std::string> wrapText(const std::string& text, float maxWidth, bool bold = false) const {
    std::vector<std::string> lines;
    std::istringstream iss(text);
    std::string word, cur;
    while (iss >> word) {
      std::string candidate = cur.empty() ? word : (cur + " " + word);
      if (measureText(candidate, bold, false) <= maxWidth) {
        cur = candidate;
      } else {
        if (!cur.empty()) lines.push_back(cur);
        cur = word;
      }
    }
    if (!cur.empty()) lines.push_back(cur);
    return lines;
  }

  void drawText(float x, float yBaseline, const std::string& text, unsigned int hex, bool bold = false, bool mono = false) const {
    if (text.empty()) return;
    ColorRGB c = hexToRgb(hex);
    glColor4f(c.r, c.g, c.b, 1.0f);
    glRasterPos2f(x, yBaseline);
    void* font = pickGlutFont(bold, mono);
    for (unsigned char ch : text) glutBitmapCharacter(font, ch);
  }

  void drawHoverBanner(int winW, const FarmSimulation& sim, const PickResult& hoveredEntity) const {
    if (!hoveredEntity.hit) return;
    std::string msg;
    if (hoveredEntity.entity.kind == SelectedEntity::Kind::Plot) {
      const auto& plots = sim.plots();
      int id = hoveredEntity.entity.plotId;
      if (id >= 0 && id < static_cast<int>(plots.size())) {
        const auto& p = plots[id];
        const CropInfo* ci = p.cropId.empty() ? nullptr : findCropById(p.cropId);
        msg = p.name + " - " + (ci ? (ci->label + " (" + std::to_string(static_cast<int>(p.progress + 0.5f)) + "%)") : "Fallow Soil");
      }
    } else {
      msg = std::string(getStructureInfo(hoveredEntity.entity.structureId).title) + " - Click for details";
    }
    if (msg.empty()) return;
    float bw = measureText(msg, false) + 22.0f;
    float bx = static_cast<float>(winW) - bw - 14.0f;
    float by = 14.0f;
    drawRect(bx, by, bw, 28.0f, 0x020617, 0.9f);
    drawBorder(bx, by, bw, 28.0f, 0x334155);
    drawText(bx + 11.0f, by + 18.0f, msg, 0xf8fafc, false);
  }

  void drawGuideModal(int winW, int winH, bool& guideOpen) {
    targets_.clear();
    drawRect(0, 0, static_cast<float>(winW), static_cast<float>(winH), 0x020617, 0.78f);

    float mw = std::min(580.0f, static_cast<float>(winW) - 40.0f);
    float mh = std::min(430.0f, static_cast<float>(winH) - 40.0f);
    float mx = (static_cast<float>(winW) - mw) * 0.5f;
    float my = (static_cast<float>(winH) - mh) * 0.5f;

    drawRect(mx, my, mw, mh, 0x0f172a);
    drawBorder(mx, my, mw, mh, 0x334155, 1.0f, 1.5f);
    drawText(mx + 20.0f, my + 28.0f, "Smart Farming 3D Simulator - C++ & FreeGLUT Guide", 0xf8fafc, true);
    drawText(mx + 20.0f, my + 48.0f, "OpenGL, FreeGLUT, GLU Quadrics, Procedural Textures & Raycast Picking", 0x94a3b8);

    UIRect closeBtn{mx + mw - 78.0f, my + 14.0f, 62.0f, 26.0f};
    drawRect(closeBtn.x, closeBtn.y, closeBtn.w, closeBtn.h, 0x1e293b);
    drawBorder(closeBtn.x, closeBtn.y, closeBtn.w, closeBtn.h, 0x475569);
    drawText(closeBtn.x + 15.0f, closeBtn.y + 18.0f, "Close", 0xf8fafc, false);
    addTarget(closeBtn, [&guideOpen]() { guideOpen = false; });

    const char* sections[][2] = {
        {"1. Hierarchical 3D Modeling", "Farmhouse, barn, silo, water tower, windmill, pond, tractor, sprinklers, and 105 crops across 6 botanical archetypes."},
        {"2. Procedural OpenGL Textures", "2D RGBA bitmaps generated in C++ for meadow grass, furrowed soil, gravel track, wood planks, water, and numbered plot signs."},
        {"3. Lighting, Fog & Weather", "Two-source OpenGL lighting with color material, dynamic weather fog, drifting clouds, and animated rain lines."},
        {"4. Spline & Particle Animation", "Catmull-Rom spline tractor loop, rotating windmill & sprinklers, and parabolic water droplet particles."},
        {"5. Raycast 3D Selection", "gluUnProject casts rays from mouse coordinates into 3D space to inspect any plot or farm structure."},
        {"6. Controls", "Left-Drag: Orbit | Right-Drag: Pan | Scroll: Zoom | Space: Pause | I: Irrigation | T: Tractor | W: Weather | R: Reset | 1-6: Plots."},
    };
    float sy = my + 74.0f;
    for (const auto& s : sections) {
      drawText(mx + 20.0f, sy, s[0], 0x6ee7b7, true);
      auto lines = wrapText(s[1], mw - 40.0f);
      sy += 17.0f;
      for (const auto& ln : lines) {
        drawText(mx + 20.0f, sy, ln, 0xcbd5e1);
        sy += 16.0f;
      }
      sy += 10.0f;
    }
  }

  std::vector<ClickTarget> targets_;
  UIRect cropGridRect_;
  float panelScroll_ = 0.0f;
  float maxPanelScroll_ = 0.0f;
  float cropScroll_ = 0.0f;
  float maxCropScroll_ = 0.0f;
  std::string cropSearch_;
  CropCategory cropCategory_ = CropCategory::All;
  bool searchFocused_ = false;
  std::string cropToAssignId_;
};

}  // namespace farm

// ============================================================================
// 7. FreeGLUT Window Callbacks & Entry Point
// ============================================================================

namespace {

struct AppContext {
  farm::FarmSimulation sim;
  farm::FarmSceneRenderer scene;
  farm::FarmUIHud hud;
  farm::SelectedEntity selected{farm::SelectedEntity::Kind::Plot, 0, farm::StructureId::Farmhouse};
  farm::PickResult hovered;
  std::string selectedCropId = "rice";
  bool guideOpen = false;

  int winW = 1280;
  int winH = 760;
  int mouseX = 0;
  int mouseY = 0;

  bool leftDragging = false;
  bool rightDragging = false;
  bool dragMoved = false;
  int dragStartX = 0;
  int dragStartY = 0;
  int lastDragX = 0;
  int lastDragY = 0;

  std::chrono::steady_clock::time_point lastTick = std::chrono::steady_clock::now();
  double saveAccum = 0.0;
};

AppContext* gApp = nullptr;

void onDisplay() {
  if (!gApp) return;
  int vpX = std::min(static_cast<int>(farm::FarmUIHud::kPanelWidth), gApp->winW);
  int vpW = std::max(1, gApp->winW - vpX);
  gApp->scene.render(vpX, 0, vpW, gApp->winH, gApp->sim, gApp->selected, gApp->hovered);
  gApp->hud.render(gApp->winW, gApp->winH, gApp->sim, gApp->scene, gApp->selected, gApp->hovered,
                   gApp->selectedCropId, gApp->guideOpen, gApp->mouseX, gApp->mouseY);
  glutSwapBuffers();
}

void onReshape(int w, int h) {
  if (!gApp) return;
  gApp->winW = std::max(640, w);
  gApp->winH = std::max(480, h);
}

void onMouse(int button, int state, int x, int y) {
  if (!gApp) return;
  gApp->mouseX = x;
  gApp->mouseY = y;

  if (button == 3 || button == 4) {
    if (state == GLUT_DOWN) {
      int dir = (button == 3) ? 1 : -1;
      if (x < farm::FarmUIHud::kPanelWidth) {
        gApp->hud.handleMouseWheel(x, y, dir);
      } else if (!gApp->guideOpen) {
        gApp->scene.zoomBy(dir > 0 ? 0.9f : 1.11f);
      }
      glutPostRedisplay();
    }
    return;
  }

  if (button == GLUT_LEFT_BUTTON) {
    if (state == GLUT_DOWN) {
      if (gApp->hud.handleMouseDown(x, y, gApp->guideOpen)) {
        glutPostRedisplay();
        return;
      }
      if (x >= farm::FarmUIHud::kPanelWidth) {
        gApp->leftDragging = true;
        gApp->dragMoved = false;
        gApp->dragStartX = gApp->lastDragX = x;
        gApp->dragStartY = gApp->lastDragY = y;
      }
    } else if (state == GLUT_UP) {
      if (gApp->leftDragging) {
        gApp->leftDragging = false;
        if (!gApp->dragMoved && x >= farm::FarmUIHud::kPanelWidth) {
          int vpX = farm::FarmUIHud::kPanelWidth;
          int vpW = std::max(1, gApp->winW - vpX);
          farm::PickResult res = gApp->scene.pickAt(x, y, vpX, 0, vpW, gApp->winH);
          if (res.hit) {
            gApp->selected = res.entity;
          }
        }
        glutPostRedisplay();
      }
    }
  } else if (button == GLUT_RIGHT_BUTTON) {
    if (state == GLUT_DOWN && !gApp->guideOpen && x >= farm::FarmUIHud::kPanelWidth) {
      gApp->rightDragging = true;
      gApp->lastDragX = x;
      gApp->lastDragY = y;
    } else if (state == GLUT_UP) {
      gApp->rightDragging = false;
    }
  }
}

void onMouseWheel(int wheel, int direction, int x, int y) {
  (void)wheel;
  if (!gApp) return;
  gApp->mouseX = x;
  gApp->mouseY = y;
  if (x < farm::FarmUIHud::kPanelWidth) {
    gApp->hud.handleMouseWheel(x, y, direction > 0 ? 1 : -1);
  } else if (!gApp->guideOpen) {
    gApp->scene.zoomBy(direction > 0 ? 0.9f : 1.11f);
  }
  glutPostRedisplay();
}

void onMotion(int x, int y) {
  if (!gApp) return;
  gApp->mouseX = x;
  gApp->mouseY = y;

  if (gApp->leftDragging) {
    int dx = x - gApp->lastDragX;
    int dy = y - gApp->lastDragY;
    if (std::abs(x - gApp->dragStartX) > 4 || std::abs(y - gApp->dragStartY) > 4) {
      gApp->dragMoved = true;
    }
    gApp->scene.orbitBy(-static_cast<float>(dx) * 0.008f, static_cast<float>(dy) * 0.008f);
    gApp->lastDragX = x;
    gApp->lastDragY = y;
    glutPostRedisplay();
  } else if (gApp->rightDragging) {
    int dx = x - gApp->lastDragX;
    int dy = y - gApp->lastDragY;
    gApp->scene.panBy(static_cast<float>(dx), static_cast<float>(dy));
    gApp->lastDragX = x;
    gApp->lastDragY = y;
    glutPostRedisplay();
  }
}

void onPassiveMotion(int x, int y) {
  if (!gApp) return;
  gApp->mouseX = x;
  gApp->mouseY = y;
  if (!gApp->guideOpen && x >= farm::FarmUIHud::kPanelWidth) {
    int vpX = farm::FarmUIHud::kPanelWidth;
    int vpW = std::max(1, gApp->winW - vpX);
    gApp->hovered = gApp->scene.pickAt(x, y, vpX, 0, vpW, gApp->winH);
  } else {
    gApp->hovered.hit = false;
  }
}

void onKeyboard(unsigned char key, int x, int y) {
  (void)x;
  (void)y;
  if (!gApp) return;

  if (gApp->hud.handleKeyboard(key)) {
    glutPostRedisplay();
    return;
  }

  if (key == 27) {
    if (gApp->guideOpen) {
      gApp->guideOpen = false;
      glutPostRedisplay();
    } else {
      gApp->sim.saveToDisk();
      glutLeaveMainLoop();
    }
  } else if (key == ' ') {
    gApp->sim.toggleSimRunning();
    gApp->sim.saveToDisk();
    glutPostRedisplay();
  } else if (key == 'i' || key == 'I') {
    gApp->sim.toggleIrrigation();
    gApp->sim.saveToDisk();
    glutPostRedisplay();
  } else if (key == 't' || key == 'T') {
    gApp->sim.toggleTractor();
    gApp->sim.saveToDisk();
    glutPostRedisplay();
  } else if (key == 'w' || key == 'W') {
    gApp->sim.cycleWeather();
    gApp->sim.saveToDisk();
    glutPostRedisplay();
  } else if (key == 'r' || key == 'R') {
    gApp->scene.setCameraPreset(farm::CameraPreset::Overview);
    glutPostRedisplay();
  } else if (key >= '1' && key <= '6') {
    gApp->selected = {farm::SelectedEntity::Kind::Plot, key - '1', farm::StructureId::Farmhouse};
    glutPostRedisplay();
  }
}

void onSpecial(int key, int x, int y) {
  (void)x;
  (void)y;
  if (!gApp || gApp->guideOpen) return;
  switch (key) {
    case GLUT_KEY_LEFT:  gApp->scene.orbitBy(-0.08f, 0.0f); break;
    case GLUT_KEY_RIGHT: gApp->scene.orbitBy(0.08f, 0.0f); break;
    case GLUT_KEY_UP:    gApp->scene.orbitBy(0.0f, 0.06f); break;
    case GLUT_KEY_DOWN:  gApp->scene.orbitBy(0.0f, -0.06f); break;
  }
  glutPostRedisplay();
}

void onTimer(int value) {
  (void)value;
  if (!gApp) return;

  auto now = std::chrono::steady_clock::now();
  float dt = std::chrono::duration<float>(now - gApp->lastTick).count();
  gApp->lastTick = now;
  dt = std::min(dt, 0.08f);

  gApp->sim.step(dt);
  gApp->scene.update(dt, gApp->sim);

  gApp->saveAccum += dt;
  if (gApp->saveAccum >= 3.0) {
    gApp->saveAccum = 0.0;
    gApp->sim.saveToDisk();
  }

  glutPostRedisplay();
  glutTimerFunc(16, onTimer, 0);
}

void onClose() {
  if (!gApp) return;
  gApp->sim.saveToDisk();
  gApp->scene.destroy();
}

}  // namespace

int main(int argc, char** argv) {
  AppContext app;
  app.sim.loadFromDisk();
  gApp = &app;

  glutInit(&argc, argv);
  glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGBA | GLUT_DEPTH);
  glutInitWindowSize(app.winW, app.winH);
  glutInitWindowPosition(80, 50);
  glutCreateWindow("Smart Farming 3D Simulator (C++ & FreeGLUT)");
  glutSetOption(GLUT_ACTION_ON_WINDOW_CLOSE, GLUT_ACTION_GLUTMAINLOOP_RETURNS);

  app.scene.init();

  glutDisplayFunc(onDisplay);
  glutReshapeFunc(onReshape);
  glutMouseFunc(onMouse);
  glutMouseWheelFunc(onMouseWheel);
  glutMotionFunc(onMotion);
  glutPassiveMotionFunc(onPassiveMotion);
  glutKeyboardFunc(onKeyboard);
  glutSpecialFunc(onSpecial);
  glutCloseFunc(onClose);
  glutTimerFunc(16, onTimer, 0);

  glutMainLoop();

  app.sim.saveToDisk();
  app.scene.destroy();
  gApp = nullptr;
  return 0;
}

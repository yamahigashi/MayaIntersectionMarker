#include <cstdint>
#include <iostream>
#include <list>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <unordered_map>
#include <vector>

static inline uint64_t splitmix64(uint64_t x) {
    x += 0x9e3779b97f4a7c15ULL;
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
    x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
    return x ^ (x >> 31);
}

static inline uint64_t hashCombine64(uint64_t h, uint64_t v) {
    h ^= splitmix64(v) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
    return h;
}

struct CacheKeyType {
    uint64_t checkA;
    uint64_t checkB;
    short kernelType;
    short collisionMode;
    bool showContourLines;
    bool selfIntersection;

    bool operator==(const CacheKeyType& other) const {
        return checkA == other.checkA &&
               checkB == other.checkB &&
               kernelType == other.kernelType &&
               collisionMode == other.collisionMode &&
               showContourLines == other.showContourLines &&
               selfIntersection == other.selfIntersection;
    }
};

struct CacheKeyHash {
    std::size_t operator()(const CacheKeyType& k) const {
        uint64_t h = 0x243f6a8885a308d3ULL;
        h = hashCombine64(h, k.checkA);
        h = hashCombine64(h, k.checkB);
        const uint64_t packed =
            (static_cast<uint64_t>(static_cast<uint16_t>(k.kernelType)) << 16) |
            static_cast<uint64_t>(static_cast<uint16_t>(k.collisionMode));
        h = hashCombine64(h, packed | (static_cast<uint64_t>(k.showContourLines) << 32));
        h = hashCombine64(h, k.selfIntersection);
        return static_cast<std::size_t>(splitmix64(h));
    }
};


struct CacheResultType {
    std::vector<int> facesA;
    std::vector<int> facesB;
};

template <typename KeyType, typename ValueType, typename HashFunc>
class LRUCache {
private:
    size_t max_size_;
    mutable std::mutex mutex_;
    std::list<std::pair<KeyType, ValueType>> list_;
    std::unordered_map<KeyType, typename std::list<std::pair<KeyType, ValueType>>::iterator, HashFunc> map_;
public:
    explicit LRUCache(size_t max_size) : max_size_(max_size) {}
    void put(const KeyType& key, const ValueType& value) {
        std::lock_guard<std::mutex> lock(mutex_);
        auto iter = map_.find(key);
        if (iter != map_.end()) {
            iter->second->second = value;
            list_.splice(list_.begin(), list_, iter->second);
        } else {
            list_.emplace_front(key, value);
            map_[key] = list_.begin();
            if (list_.size() > max_size_) {
                map_.erase(list_.back().first);
                list_.pop_back();
            }
        }
    }
    bool tryGet(const KeyType& key, ValueType& outValue) {
        std::lock_guard<std::mutex> lock(mutex_);
        auto iter = map_.find(key);
        if (iter != map_.end()) {
            list_.splice(list_.begin(), list_, iter->second);
            outValue = iter->second->second;
            return true;
        }
        return false;
    }
};

#define REQUIRE(cond) do { \
    if (!(cond)) { \
        std::cerr << "[FAIL] " << #cond << " at line " << __LINE__ << "\n"; \
        return 1; \
    } \
} while (0)

int main() {
    CacheKeyHash hasher;
    // 1. Non-symmetric 64-bit hash check: (A, B) != (B, A) and upper-32-bit sensitivity
    CacheKeyType kAB{0x123456789ABCDEF0ULL, 0x0FEDCBA987654321ULL, 0, 0, false, false};
    CacheKeyType kBA{0x0FEDCBA987654321ULL, 0x123456789ABCDEF0ULL, 0, 0, false, false};
    CacheKeyType kUpperDiff{0x923456789ABCDEF0ULL, 0x0FEDCBA987654321ULL, 0, 0, false, false};
    REQUIRE(hasher(kAB) != hasher(kBA));
    REQUIRE(hasher(kAB) != hasher(kUpperDiff));

    // 2. kernelType & collisionMode differentiation + compact vector payload
    CacheKeyType kOct{kAB.checkA, kAB.checkB, 1, 0, false, false};
    CacheKeyType kK2K{kAB.checkA, kAB.checkB, 0, 1, false, false};
    LRUCache<CacheKeyType, CacheResultType, CacheKeyHash> cache(16);
    cache.put(kAB, {{1, 4}, {2}});
    cache.put(kOct, {{3}, {4}});
    cache.put(kK2K, {{5}, {6}});

    CacheKeyType contours = kAB;
    contours.showContourLines = true;
    CacheResultType r;
    CacheKeyType self = kAB;
    self.selfIntersection = true;
    REQUIRE(hasher(self) != hasher(kAB));
    REQUIRE(!cache.tryGet(self, r));
    cache.put(self, {{0, 2}, {}});
    REQUIRE(cache.tryGet(self, r) && r.facesA.size() == 2 && r.facesB.empty());
    REQUIRE(!cache.tryGet(contours, r));
    cache.put(contours, {{7}, {8}});
    REQUIRE(cache.tryGet(contours, r) && r.facesA[0] == 7);
    REQUIRE(cache.tryGet(kAB, r) && r.facesA.size() == 2 && r.facesA[0] == 1 && r.facesB[0] == 2);
    REQUIRE(cache.tryGet(kOct, r) && r.facesA.size() == 1 && r.facesA[0] == 3);
    REQUIRE(cache.tryGet(kK2K, r) && r.facesA.size() == 1 && r.facesA[0] == 5);
    REQUIRE(!cache.tryGet(kBA, r));
    REQUIRE(!cache.tryGet(kUpperDiff, r));

    // 3. Concurrent thread-safety stress test (4 threads x 1000 ops)
    std::vector<std::thread> threads;
    for (int t = 0; t < 4; ++t) {
        threads.emplace_back([&cache, t]() {
            for (int i = 0; i < 1000; ++i) {
                CacheKeyType k{
                    static_cast<uint64_t>(i % 32) | (static_cast<uint64_t>(t) << 40),
                    static_cast<uint64_t>((i * 7 + t) % 32),
                    static_cast<short>(t % 3),
                    static_cast<short>(i % 2), false, false
                };
                cache.put(k, {{i}, {t}});
                CacheResultType out;
                cache.tryGet(k, out);
            }
        });
    }
    for (auto& th : threads) th.join();

    std::cout << "Cache & thread-safety tests passed.\n";
    return 0;
}

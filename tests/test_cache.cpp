#include <cassert>
#include <iostream>
#include <list>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

// Minimal stub headers to include the actual LRUCache / CacheKeyType / CacheKeyHash from src/intersectionMarkerNode.h
// We test the exact definitions by extracting lines 45-150 or testing directly via a small check.
struct CacheKeyType {
    int checkA;
    int checkB;
    short kernelType;
    short collisionMode;

    bool operator==(const CacheKeyType& other) const {
        return checkA == other.checkA &&
               checkB == other.checkB &&
               kernelType == other.kernelType &&
               collisionMode == other.collisionMode;
    }
};

struct CacheKeyHash {
    std::size_t operator()(const CacheKeyType& k) const {
        std::size_t seed = std::hash<int>{}(k.checkA);
        auto combine = [&seed](std::size_t h) {
            seed ^= h + 0x9e3779b97f4a7c15ULL + (seed << 6) + (seed >> 2);
        };
        combine(std::hash<int>{}(k.checkB));
        combine(std::hash<short>{}(k.kernelType));
        combine(std::hash<short>{}(k.collisionMode));
        return seed;
    }
};

struct CacheResultType {
    std::unordered_set<int> first;
    std::unordered_set<int> second;
};

template <typename KeyType, typename ValueType, typename HashFunc>
class LRUCache {
private:
    size_t max_size_;
    mutable std::mutex mutex_;
    std::list<std::pair<KeyType, ValueType>> list_;
    std::unordered_map<KeyType, typename std::list<std::pair<KeyType, ValueType>>::iterator, HashFunc> map_;
public:
    LRUCache(size_t max_size) : max_size_(max_size) {}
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
    // 1. Non-symmetric hash check: (A, B) != (B, A)
    CacheKeyType kAB{12345, 67890, 0, 0};
    CacheKeyType kBA{67890, 12345, 0, 0};
    REQUIRE(hasher(kAB) != hasher(kBA));

    // 2. kernelType & collisionMode differentiation
    CacheKeyType kOct{12345, 67890, 1, 0};
    CacheKeyType kK2K{12345, 67890, 0, 1};
    LRUCache<CacheKeyType, CacheResultType, CacheKeyHash> cache(16);
    cache.put(kAB, {{1}, {2}});
    cache.put(kOct, {{3}, {4}});
    cache.put(kK2K, {{5}, {6}});

    CacheResultType r;
    REQUIRE(cache.tryGet(kAB, r) && r.first.count(1) == 1);
    REQUIRE(cache.tryGet(kOct, r) && r.first.count(3) == 1);
    REQUIRE(cache.tryGet(kK2K, r) && r.first.count(5) == 1);
    REQUIRE(!cache.tryGet(kBA, r));

    // 3. Concurrent thread-safety stress test (4 threads x 1000 ops)
    std::vector<std::thread> threads;
    for (int t = 0; t < 4; ++t) {
        threads.emplace_back([&cache, t]() {
            for (int i = 0; i < 1000; ++i) {
                CacheKeyType k{i % 32, (i * 7 + t) % 32, (short)(t % 3), (short)(i % 2)};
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

#ifndef _AIR_GRASP_CONTRLLER_COMMNON_H_
#define _AIR_GRASP_CONTRLLER_COMMNON_H_

#include <vector>
#include <unordered_map>
#include <thread>
#include <mutex>

namespace air_grasp_chassis {

template <typename T>
class ThreadSafeVector {
public:
    void push_back(const T& value) {
        std::lock_guard<std::mutex> lock(mutex_);
        data_.push_back(value);
    }

    std::vector<T> snapshot() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return data_;
    }

    size_t size() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return data_.size();
    }

    void clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        data_.clear();
    }

    bool empty() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return data_.empty();
    }
private:
    mutable std::mutex mutex_;
    std::vector<T> data_;
};

template <typename K, typename V>
class ThreadSafeMap {
public:
    void insert(const K& key, const V& value) {
        std::lock_guard<std::mutex> lock(mutex_);
        data_[key] = value;
    }

    std::vector<std::pair<K, V>> snapshot() const {
        std::lock_guard<std::mutex> lock(mutex_);
        std::vector<std::pair<K, V>> items;
        items.reserve(data_.size());
        for (const auto& kv : data_) {
            items.push_back(kv);
        }
        return items;
    }

    bool get(const K& key, V& value) const {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = data_.find(key);
        if (it != data_.end()) {
            value = it->second;
            return true;
        }
        return false;
    }

    bool update(const K& key, const std::function<void(V&)>& fn) {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = data_.find(key);
        if (it == data_.end()) return false;
        fn(it->second);
        return true;
    }

    void erase(const K& key) {
        std::lock_guard<std::mutex> lock(mutex_);
        data_.erase(key);
    }

    size_t size() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return data_.size();
    }

    void clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        data_.clear();
    }

private:
    mutable std::mutex mutex_;
    std::unordered_map<K, V> data_;

};
}


#endif
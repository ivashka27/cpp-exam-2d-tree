#pragma once
#include <cstddef>
#include <iosfwd>
#include <iterator>
#include <optional>
#include <string>
#include <utility>
#include <set>
#include <memory>
#include <vector>
#include <algorithm>
class Point {
public:
    Point(double x, double y);
    double x() const;
    double y() const;
    double distance(const Point&) const;
    bool operator<(const Point&) const;
    bool operator>(const Point&) const;
    bool operator<=(const Point&) const;
    bool operator>=(const Point&) const;
    bool operator==(const Point&) const;
    bool operator!=(const Point&) const;
    friend std::ostream& operator<<(std::ostream&, const Point&);
private:
    double x1;
    double y1;
};

class Rect {
public:
    Rect(const Point& left_bottom, const Point& right_top);
    double xmin() const;
    double ymin() const;
    double xmax() const;
    double ymax() const;
    double distance(const Point&) const;
    bool contains(const Point&) const;
    bool intersects(const Rect&) const;
    double min_x;
    double max_x;
    double min_y;
    double max_y;
};

namespace rbtree {
class PointSet {
public:
    class iterator {
    public:
        using iterator_category = std::forward_iterator_tag;
        using value_type = Point;
        using difference_type = std::ptrdiff_t;
        using pointer = const Point*;
        using reference = const Point&;
        reference operator*() const;
        pointer operator->() const;
        iterator& operator++();
        iterator operator++(int);
        friend bool operator==(const iterator&, const iterator&);
        friend bool operator!=(const iterator&, const iterator&);
    private:
        std::set<Point>::const_iterator b_1;
        std::shared_ptr<const std::vector<Point>> a_1;
        std::size_t idx = 0;
        bool is_view = false;
        friend class PointSet;
    };
    PointSet(const std::string& filename = {});
    bool empty() const;
    std::size_t size() const;
    void put(const Point&);
    bool contains(const Point&) const;
    iterator begin() const;
    iterator end() const;
    std::pair<iterator, iterator> range(const Rect&) const;
    std::optional<Point> nearest(const Point&) const;
    std::pair<iterator, iterator> nearest(const Point&, std::size_t k) const;
    friend std::ostream& operator<<(std::ostream&, const PointSet&);
private:
    std::set<Point> point;
};
}

namespace kdtree {
class PointSet {
private:
    struct Node {
        Point val;
        int p = -1;
        int left = -1;
        int right = -1;
    };
public:
    class iterator {
    public:
        using iterator_category = std::forward_iterator_tag;
        using value_type = Point;
        using difference_type = std::ptrdiff_t;
        using pointer = const Point*;
        using reference = const Point&;

        reference operator*() const;
        pointer operator->() const;
        iterator& operator++();
        iterator operator++(int);
        friend bool operator==(const iterator&, const iterator&);
        friend bool operator!=(const iterator&, const iterator&);
    private:
        const std::vector<Node>* tree = nullptr;
        int node = -1;
        std::shared_ptr<const std::vector<Point>> res;
        std::size_t idx = 0;
        friend class PointSet;
    };
    PointSet(const std::string& filename = {});
    bool empty() const;
    std::size_t size() const;
    void put(const Point&);
    bool contains(const Point&) const;
    iterator begin() const;
    iterator end() const;
    std::pair<iterator, iterator> range(const Rect&) const;
    std::optional<Point> nearest(const Point&) const;
    std::pair<iterator, iterator> nearest(const Point&, std::size_t k) const;
    friend std::ostream& operator<<(std::ostream&, const PointSet&);
private:
    static std::pair<iterator, iterator> Result(std::vector<Point> point);
    std::vector<Point> findNear(const Point& query, std::size_t k) const;
    std::vector<Node> nodes;
};
}

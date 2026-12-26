#pragma once

#include <cstddef>
#include <iosfwd>
#include <iterator>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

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
    double x_, y_;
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

private:
    Point lower_, upper_;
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
        friend class PointSet;
        std::set<Point>::const_iterator current_{};
        std::shared_ptr<const std::vector<Point>> result_;
        std::size_t position_ = 0;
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
    std::set<Point> points_;
    static std::pair<iterator, iterator> make_result(std::vector<Point> points);
};
} // namespace rbtree

namespace kdtree {
class PointSet {
    static constexpr std::size_t none = static_cast<std::size_t>(-1);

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
        friend class PointSet;
        const PointSet* tree_ = nullptr;
        std::shared_ptr<const std::vector<Point>> result_;
        std::size_t position_ = none;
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
    struct Node {
        Point point;
        Rect region;
        bool split_x;
        std::size_t parent;
        std::size_t left = none;
        std::size_t right = none;

        bool goes_left(const Point& p) const;
        Rect child_region(bool left_child) const;
    };

    std::vector<Node> nodes_;
    std::size_t next(std::size_t index) const;
    static std::pair<iterator, iterator> make_result(std::vector<Point> points);
};
} // namespace kdtree

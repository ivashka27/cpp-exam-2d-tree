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
    double x_;
    double y_;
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
    Point left_bottom_;
    Point right_top_;
};

namespace rbtree {
class PointSet {
    using Storage = std::set<Point>;

public:
    class iterator {
    public:
        using iterator_category = std::forward_iterator_tag;
        using value_type = Point;
        using difference_type = std::ptrdiff_t;
        using pointer = const Point*;
        using reference = const Point&;

        iterator() = default;
        reference operator*() const;
        pointer operator->() const;
        iterator& operator++();
        iterator operator++(int);
        friend bool operator==(const iterator&, const iterator&);
        friend bool operator!=(const iterator&, const iterator&);

    private:
        friend class PointSet;
        iterator(const Storage*, Storage::const_iterator,
                 std::shared_ptr<const Storage> owner = {});

        const Storage* source_ = nullptr;
        Storage::const_iterator position_{};
        std::shared_ptr<const Storage> owner_;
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
    static std::pair<iterator, iterator> make_range(Storage);

    Storage points_;
};
} // namespace rbtree

namespace kdtree {
class PointSet {
    static constexpr std::size_t no_node = static_cast<std::size_t>(-1);

    struct Node {
        Point point;
        Rect bounds;
        std::size_t parent;
        bool split_x;
        std::size_t left = no_node;
        std::size_t right = no_node;

        bool goes_left(const Point&) const;
        Rect child_bounds(bool left_child) const;
    };

public:
    class iterator {
    public:
        using iterator_category = std::forward_iterator_tag;
        using value_type = Point;
        using difference_type = std::ptrdiff_t;
        using pointer = const Point*;
        using reference = const Point&;

        iterator() = default;
        reference operator*() const;
        pointer operator->() const;
        iterator& operator++();
        iterator operator++(int);
        friend bool operator==(const iterator&, const iterator&);
        friend bool operator!=(const iterator&, const iterator&);

    private:
        friend class PointSet;
        iterator(const PointSet*, std::size_t);
        iterator(std::shared_ptr<const std::vector<Point>>, std::size_t);

        const PointSet* tree_ = nullptr;
        std::shared_ptr<const std::vector<Point>> result_;
        std::size_t index_ = no_node;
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
    std::size_t find(const Point&) const;
    static std::pair<iterator, iterator> make_range(std::vector<Point>);

    std::vector<Node> nodes_;
};
} // namespace kdtree

#pragma once

#include <algorithm>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

namespace mesh_tools::viewer
{

// Id of a scene item: mesh, glyph set or filter (one id space, never reused).
using ObjectId = uint64_t;

// One selected thing: a whole scene item (mesh, glyph set, filter), or a cell
// block / cell of a mesh.
struct SelectionItem
{
    enum class Kind
    {
        Object,
        Block,
        Cell,
    };

    Kind kind = Kind::Object;
    ObjectId object = 0;
    uint32_t block = 0; // Block, Cell
    uint64_t cell = 0;  // Cell

    static SelectionItem make_object(ObjectId id)
    {
        return {Kind::Object, id, 0, 0};
    }
    static SelectionItem make_block(ObjectId id, uint32_t block)
    {
        return {Kind::Block, id, block, 0};
    }
    static SelectionItem make_cell(ObjectId id, uint32_t block, uint64_t cell)
    {
        return {Kind::Cell, id, block, cell};
    }
    // One level up: a cell's block, a block's object; nullopt for an object (the top).
    std::optional<SelectionItem> parent() const
    {
        switch (kind)
        {
        case Kind::Cell:
            return make_block(object, block);
        case Kind::Block:
            return make_object(object);
        default:
            return std::nullopt;
        }
    }
    bool operator==(const SelectionItem&) const = default;
};

// The current selection: any number of items (Shift+click adds / removes).
// The last item is the primary one: the Properties panel shows it and the
// next click drills down from it.
struct Selection
{
    std::vector<SelectionItem> items;

    bool empty() const
    {
        return items.empty();
    }
    const SelectionItem* primary() const
    {
        return items.empty() ? nullptr : &items.back();
    }
    void clear()
    {
        items.clear();
    }
    // Replaces the selection by one item.
    void set(const SelectionItem& item)
    {
        items.assign(1, item);
    }
    bool contains(const SelectionItem& item) const
    {
        return std::find(items.begin(), items.end(), item) != items.end();
    }
    // Adds the item (as the new primary) or removes it if already selected.
    void toggle(const SelectionItem& item)
    {
        const auto it = std::find(items.begin(), items.end(), item);
        if (it != items.end())
        {
            items.erase(it);
        }
        else
        {
            items.push_back(item);
        }
    }
    // Drops everything belonging to an object (e.g. when it is removed).
    void remove_object(ObjectId id)
    {
        std::erase_if(items, [id](const SelectionItem& i) { return i.object == id; });
    }
    // For the entity browser: is the object row / block row selected?
    // A block row also counts as selected when one of its cells is.
    bool object_selected(ObjectId id) const
    {
        return contains(SelectionItem::make_object(id));
    }
    bool block_selected(ObjectId id, uint32_t block) const
    {
        return std::any_of(items.begin(), items.end(), [&](const SelectionItem& i) {
            return i.object == id && i.kind != SelectionItem::Kind::Object && i.block == block;
        });
    }
    bool operator==(const Selection&) const = default;
};

// What a pick (click into the viewport) hit.
struct PickHit
{
    ObjectId object = 0;
    uint32_t block = 0;
    uint64_t cell = 0;
};

// Modifier keys held while clicking.
struct ClickModifiers
{
    bool toggle = false; // Shift: add / remove instead of replacing
    bool up = false;     // Ctrl: one level up
    bool block = false;  // B: select whole cell blocks
};

// Applies a click to the selection. Two levels, object and cell:
//   * click on an object that is not the primary's   -> select that object
//   * click on the primary object (or one of its cells / blocks) -> select the clicked cell
//   * click into empty space                         -> clear
//   * B + click                                      -> select the clicked cell block
//   * Shift + click   -> toggle the clicked item at the level of the primary
//                        (object, cell, or block with B); nothing selected: object
//   * Ctrl + click    -> one level up: cells -> their blocks -> their objects; objects stay
void apply_pick(Selection& selection, const std::optional<PickHit>& hit, ClickModifiers modifiers);

// What Ctrl+A can select from (the scene, kept out of here so it can be tested alone).
struct SelectAllSource
{
    std::vector<ObjectId> objects;                         // the meshes shown, in scene order
    std::function<uint32_t(ObjectId)> num_blocks;          // cell blocks of an object
    std::function<uint64_t(ObjectId, uint32_t)> num_cells; // cells of a block
};

// Ctrl+A: everything on the level of the primary item.
//   * nothing or an object selected -> all objects (meshes)
//   * a block selected              -> all blocks of the objects with a selected block
//   * a cell selected               -> all cells of the primary's block; above `max_cells` the
//                                      block itself (one item, same highlight) and false returned
// The primary item stays the primary.
bool select_all(Selection& selection, const SelectAllSource& source, uint64_t max_cells);

} // namespace mesh_tools::viewer

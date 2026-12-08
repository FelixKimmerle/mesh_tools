#include "selection.hpp"

namespace mesh_tools::viewer
{

namespace
{

void go_up(Selection& s)
{
    std::vector<SelectionItem> parents;
    for (const auto& item : s.items)
    {
        if (const auto p = item.parent(); p && std::find(parents.begin(), parents.end(), *p) == parents.end())
        {
            parents.push_back(*p);
        }
    }
    // Keep the primary's parent last (it stays the primary).
    if (const SelectionItem* primary = s.primary(); primary && primary->parent())
    {
        std::erase(parents, *primary->parent());
        parents.push_back(*primary->parent());
    }
    s.items = std::move(parents);
}

} // namespace

void apply_pick(Selection& s, const std::optional<PickHit>& hit, ClickModifiers mod)
{
    if (mod.up)
    {
        go_up(s);
        return;
    }
    if (!hit)
    {
        if (!mod.toggle)
        {
            s.clear();
        }
        return;
    }

    const SelectionItem object = SelectionItem::make_object(hit->object);
    const SelectionItem block = SelectionItem::make_block(hit->object, hit->block);
    const SelectionItem cell = SelectionItem::make_cell(hit->object, hit->block, hit->cell);

    if (mod.toggle)
    {
        const SelectionItem* primary = s.primary();
        if (mod.block)
        {
            s.toggle(block);
        }
        else if (primary && primary->kind != SelectionItem::Kind::Object)
        {
            s.toggle(primary->kind == SelectionItem::Kind::Block ? block : cell);
        }
        else
        {
            s.toggle(object);
        }
        return;
    }

    if (mod.block)
    {
        s.set(block);
        return;
    }
    const SelectionItem* primary = s.primary();
    if (primary && primary->object == hit->object)
    {
        s.set(cell); // drill down into the object, or a sibling cell
    }
    else
    {
        s.set(object);
    }
}

} // namespace mesh_tools::viewer

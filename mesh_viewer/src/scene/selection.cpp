#include "selection.hpp"

namespace mesh_tools::viewer
{

namespace
{

// Every item one level up (objects have none above: they stay), without duplicates.
void go_up(Selection& s)
{
    auto up = [](const SelectionItem& item) { return item.parent().value_or(item); };
    std::vector<SelectionItem> parents;
    for (const auto& item : s.items)
    {
        if (const SelectionItem p = up(item); std::find(parents.begin(), parents.end(), p) == parents.end())
        {
            parents.push_back(p);
        }
    }
    // Keep the primary's parent last (it stays the primary).
    if (const SelectionItem* primary = s.primary())
    {
        const SelectionItem p = up(*primary);
        std::erase(parents, p);
        parents.push_back(p);
    }
    s.items = std::move(parents);
}

} // namespace

bool select_all(Selection& s, const SelectAllSource& src, uint64_t max_cells)
{
    const std::optional<SelectionItem> primary = s.primary() ? std::optional(*s.primary()) : std::nullopt;
    std::vector<SelectionItem> all;
    bool complete = true;
    if (!primary || primary->kind == SelectionItem::Kind::Object)
    {
        for (ObjectId id : src.objects)
        {
            all.push_back(SelectionItem::make_object(id));
        }
    }
    else if (primary->kind == SelectionItem::Kind::Block)
    {
        std::vector<ObjectId> objects;
        for (const SelectionItem& item : s.items)
        {
            if (item.kind == SelectionItem::Kind::Block &&
                std::find(objects.begin(), objects.end(), item.object) == objects.end())
            {
                objects.push_back(item.object);
            }
        }
        for (ObjectId id : objects)
        {
            for (uint32_t b = 0, n = src.num_blocks(id); b < n; ++b)
            {
                all.push_back(SelectionItem::make_block(id, b));
            }
        }
    }
    else
    {
        const uint64_t n = src.num_cells(primary->object, primary->block);
        if (n > max_cells)
        {
            all.push_back(SelectionItem::make_block(primary->object, primary->block));
            complete = false;
        }
        else
        {
            // the cells of other blocks / objects that were selected stay
            for (const SelectionItem& item : s.items)
            {
                if (!(item.kind == SelectionItem::Kind::Cell && item.object == primary->object &&
                      item.block == primary->block))
                {
                    all.push_back(item);
                }
            }
            for (uint64_t c = 0; c < n; ++c)
            {
                all.push_back(SelectionItem::make_cell(primary->object, primary->block, c));
            }
        }
    }
    // the primary stays the primary (last)
    if (primary && std::find(all.begin(), all.end(), *primary) != all.end())
    {
        std::erase(all, *primary);
        all.push_back(*primary);
    }
    s.items = std::move(all);
    return complete;
}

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

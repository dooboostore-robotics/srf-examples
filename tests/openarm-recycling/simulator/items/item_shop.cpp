#include "items/item_shop.hpp"

#include <algorithm>
#include <stdexcept>

#include "items/file_items.hpp"
#include "items/shapes/bottle_shape.hpp"
#include "items/shapes/can_shape.hpp"
#include "items/shapes/bracket_shape.hpp"
#include "items/shapes/crumple_shape.hpp"
#include "items/shapes/dish_shape.hpp"
#include "items/shapes/glove_shape.hpp"
#include "items/shapes/pack_shape.hpp"
#include "items/shapes/sheet_shape.hpp"
#include "items/shapes/tube_shape.hpp"
#include "prints/print_list.hpp"
#include "prints/print_maker.hpp"

namespace openarm_recycling {

using srf_engine::Json;

namespace {

std::unique_ptr<PrintSource> prints_of(const Json& prints, const std::string& file, const srf_simulator::Paths& paths, const std::filesystem::path& folder) {
  if (!prints.is_array()) return std::make_unique<PrintMaker>(prints, folder);
  std::vector<std::string> list;
  for (const auto& one : prints.as_array()) list.push_back(srf_engine::yaml::resolve_path(one.as_string(), file, paths));
  return std::make_unique<PrintList>(std::move(list));
}

std::unique_ptr<ItemMaker> shape_of(const std::string& name, const std::string& kind, const Json& shapes, PrintSource& prints) {
  if (!shapes.contains(name)) throw std::runtime_error("items: no shape named " + name);
  const Json& values = shapes[name];
  Recipe recipe{kind, name, values, values.contains("crush") ? values["crush"] : shapes["crush"], prints};
  const std::string form = values["form"].as_string();
  if (form == "can") return std::make_unique<CanShape>(std::move(recipe));
  if (form == "bottle") return std::make_unique<BottleShape>(std::move(recipe));
  if (form == "pack") return std::make_unique<PackShape>(std::move(recipe));
  if (form == "dish") return std::make_unique<DishShape>(std::move(recipe));
  if (form == "tube") return std::make_unique<TubeShape>(std::move(recipe));
  if (form == "crumple") return std::make_unique<CrumpleShape>(std::move(recipe));
  if (form == "sheet") return std::make_unique<SheetShape>(std::move(recipe));
  if (form == "bracket") return std::make_unique<BracketShape>(std::move(recipe));
  if (form == "glove") return std::make_unique<GloveShape>(std::move(recipe));
  throw std::runtime_error("items: " + name + ": no form named " + form);
}

template <class List, class Share>
auto& pick(const List& list, Share share, Dice& dice) {
  double at = 0.0, total = 0.0;
  for (const auto& one : list) total += share(one);
  const double drawn = dice.range(0.0, total);
  const auto found = std::find_if(list.begin(), list.end(), [&](const auto& one) { return drawn < (at += share(one)); });
  if (found == list.end()) throw std::runtime_error("items: nothing has a share");
  return *found;
}

}  // namespace

ItemShop::ItemShop(const Json& items, const std::string& file, const srf_simulator::Paths& paths, const std::filesystem::path& folder) : prints_(prints_of(items["prints"], file, paths, folder)) {
  for (const auto& [name, values] : items["kinds"].as_object()) {
    Kind kind{values["share"].as_double(), {}};
    double made = 0.0;
    if (values.contains("made")) for (const auto& [shape, share] : values["made"].as_object()) {
      kind.makers.emplace_back(share.as_double(), shape_of(shape, name, items["shapes"], *prints_));
      shapes_[shape] = kind.makers.back().second.get();
      made += share.as_double();
    }
    if (made < 0.999) kind.makers.emplace_back(1.0 - made, std::make_unique<FileItems>(name, values, *prints_, file, paths));
    kinds_.push_back(std::move(kind));
  }
}

Json ItemShop::only(Json items, const std::string& set) {
  const Json theirs = items[set];
  for (const auto& [name, files] : theirs["files"].as_object()) items["kinds"][name]["files"] = files, items["kinds"][name]["made"] = Json::object(), items["kinds"][name]["measured"] = Json::object();
  items["prints"] = theirs["prints"];
  return items;
}

Item ItemShop::make(const std::string& shape, Dice& dice) const {
  const auto found = shapes_.find(shape);
  if (found == shapes_.end()) throw std::runtime_error("items: no kind makes " + shape);
  return found->second->make(dice);
}

Item ItemShop::make(Dice& dice) const {
  const Kind& kind = pick(kinds_, [](const Kind& one) { return one.share; }, dice);
  if (kind.makers.size() == 1) return kind.makers.front().second->make(dice);
  return pick(kind.makers, [](const auto& one) { return one.first; }, dice).second->make(dice);
}

}  // namespace openarm_recycling

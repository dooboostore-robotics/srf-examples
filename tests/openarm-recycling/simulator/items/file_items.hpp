#pragma once
// 물건 파일 하나를 골라 크기 · 겉그림을 흔든다. 파일 이름에 crushed 가 든 것이 찌그러진 것이다
#include <string>
#include <vector>

#include "items/item_maker.hpp"
#include "prints/print_source.hpp"

namespace openarm_recycling {

class FileItems : public ItemMaker {
 public:
  // values: 설정의 items/kinds/<종류> · file: 그 설정 파일 (./ 의 기준)
  FileItems(std::string kind, const srf_engine::Json& values, PrintSource& prints, const std::string& file, const srf_simulator::Paths& paths);
  [[nodiscard]] Item make(Dice& dice) const override;

 private:
  void paint(Item& item, Dice& dice) const;
  static void reshape(Item& item, double x, double y, double z);

  std::string kind_, textures_;
  srf_engine::Json values_;
  PrintSource& prints_;
  std::vector<srf_simulator::ObjectConfig> whole_, crushed_, measured_;  // measured: 크기를 아는 것. 늘이지도 칠하지도 않는다
};

}  // namespace openarm_recycling

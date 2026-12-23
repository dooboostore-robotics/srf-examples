#pragma once
// 진짜 · 복제 두 창을 나란히
#include <QGuiApplication>
#include <QScreen>
#include <QWidget>

#include <string>

namespace physical_ai::twin {

// place = left | right: 화면의 반쪽. 비면 1100 x 800
inline void place_window(QWidget& window, const std::string& place) {
  const QRect screen = QGuiApplication::primaryScreen()->availableGeometry();
  const int half = screen.width() / 2, title = 40;  // 창 제목줄 몫
  if (place == "left" || place == "right") window.setGeometry(screen.left() + (place == "right" ? half : 0), screen.top() + title, half, screen.height() - title);
  else window.resize(1100, 800);
}

}  // namespace physical_ai::twin

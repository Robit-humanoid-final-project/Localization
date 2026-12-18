#include "localization.hpp"
#include "mainwindow.hpp"

#include <QApplication>
#include <QDebug>
#include <exception>
#include <rclcpp/rclcpp.hpp>

int main(int argc, char* argv[])
{
    QApplication app(argc, argv);
    MainWindow window;
    if (!window.load())
    {
        qDebug() << "UI 로드 실패:" << window.loadError();
        return -1;
    }

    rclcpp::init(0, nullptr);
    int result = 1;
    try {
        LocalizationApp localization(window);
        result = localization.run(app);
    } catch (const std::exception& e) {
        qCritical() << e.what();
    }
    rclcpp::shutdown();
    return result;
}

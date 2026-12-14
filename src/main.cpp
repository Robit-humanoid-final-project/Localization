#include "localization.hpp"
#include "mainwindow.hpp"

#include <QApplication>
#include <QDebug>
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
    LocalizationApp localization(window);
    const int result = localization.run(app);
    rclcpp::shutdown();
    return result;
}

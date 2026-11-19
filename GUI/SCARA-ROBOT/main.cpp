#include "mainwindow.h"
#include "dialog.h"

#include <QApplication>

int main(int argc, char *argv[])
{
    QApplication a(argc, argv);

    // Mo giao dien Login truoc
    Dialog login;

    // Cho nguoi dung dang nhap
    if (login.exec() == QDialog::Accepted)
    {
        // Dang nhap thanh cong
        MainWindow w;
        w.show();
        return a.exec();

        return a.exec();
    }

    // Neu dong Login hoac dang nhap that bai
    // thi thoat chuong trinh*/
    return 0;
}
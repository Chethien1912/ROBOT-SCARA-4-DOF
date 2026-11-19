#include "dialog.h"
#include "ui_dialog.h"

Dialog::Dialog(QWidget *parent)
    : QDialog(parent)
    , ui(new Ui::Dialog)
{
    ui->setupUi(this);

    // An mat khau
    ui->Password->setEchoMode(QLineEdit::Password);

    // Xoa thong bao
    ui->label->setText("");
}

Dialog::~Dialog()
{
    delete ui;
}


// =========================
// NUT DANG NHAP
// =========================
void Dialog::on_Button_signup_clicked()
{
    QString username = ui->User_name->text();
    QString password = ui->Password->text();

    if (username == "thaybaroibeo" && password == "1234")
    {
        ui->label->setText("Dang nhap thanh cong");

        // Cho phep dong Dialog
        accept();
    }
    else
    {
        ui->label->setText("Sai username hoac password");

        ui->Password->clear();
        ui->Password->setFocus();
    }
}


// =========================
// NUT THOAT
// =========================
void Dialog::on_Button_logout_clicked()
{
    reject();
}
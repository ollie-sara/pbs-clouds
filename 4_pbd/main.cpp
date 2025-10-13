#include "PBSApp.h"
#include "PBDApp.h"

int main(int argc, char *argv[])
{
    PBDApp pbdapp;
    PBSApp pbsapp(std::make_shared<PBDApp>(pbdapp));
    pbsapp.launch();

    return 0;
}
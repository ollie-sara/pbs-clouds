#include "PBSApp.h"
#include "CASDemoApp.h"

int main(int argc, char *argv[])
{
    CASDemoApp app;
    PBSApp pbsapp(std::make_shared<CASDemoApp>(app));
    pbsapp.launch();

    return 0;
}
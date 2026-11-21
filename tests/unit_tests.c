#include "greatest.h"

GREATEST_MAIN_DEFS();

SUITE_EXTERN(pbd_suite);

int main(int argc, char** argv)
{
    GREATEST_MAIN_BEGIN();
    RUN_SUITE(pbd_suite);
    GREATEST_MAIN_END();
}

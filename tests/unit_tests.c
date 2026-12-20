#include "greatest.h"

#define PBD_IMPLEMENTATION
#include "pbd.h"

GREATEST_MAIN_DEFS();

SUITE_EXTERN(pbd_suite);
SUITE_EXTERN(integration_suite);
SUITE_EXTERN(rig_suite);
SUITE_EXTERN(collision_suite);
SUITE_EXTERN(clip_suite);

int main(int argc, char** argv)
{
    GREATEST_MAIN_BEGIN();
    RUN_SUITE(pbd_suite);
    RUN_SUITE(integration_suite);
    RUN_SUITE(rig_suite);
    RUN_SUITE(collision_suite);
    RUN_SUITE(clip_suite);
    GREATEST_MAIN_END();
}

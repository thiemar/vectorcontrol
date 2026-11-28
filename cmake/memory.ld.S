/*
 * The application's memory regions, from the board's µBL board file: run through the C
 * preprocessor with boards/<board>/mubl and third_party/mubl/src on the include path, and
 * included by boards/<board>/app.ld.
 *
 * Flash: the application region µBL writes (MUBL_APP_BASE, MUBL_APP_SIZE).  RAM: everything
 * after the handoff block µBL keeps at the start of RAM (MUBL_RAM_RESERVED bytes).
 */
#include "board.h"
#include "mubl_config.h"

MEMORY
{
    flash (rx) : ORIGIN = MUBL_APP_BASE, LENGTH = MUBL_APP_SIZE
    sram (rwx) : ORIGIN = MUBL_RAM_BASE + MUBL_RAM_RESERVED, LENGTH = MUBL_RAM_SIZE - MUBL_RAM_RESERVED
}

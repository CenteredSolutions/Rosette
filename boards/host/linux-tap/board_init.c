// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

#include "board.h"

#include <stdio.h>

void board_init(void) {
    setvbuf(stdout, NULL, _IOLBF, 0);
}

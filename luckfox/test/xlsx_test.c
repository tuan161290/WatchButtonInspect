/* Makes the workbook of every CSV file named (components/result/result_xlsx.c); xlsx_test.py looks at them. */
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include "result_xlsx.h"

int main(int argc, char **argv)
{
    for (int i = 1; i < argc; i++) {
        const int e = result_xlsx_make(argv[i]) ? 0 : errno;
        printf("%s: %s\n", argv[i], e ? strerror(e) : "ok");
    }
    return 0;
}

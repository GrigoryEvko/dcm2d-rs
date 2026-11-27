/*
 * A preload shim that starts a journal of the original DCM in each dimension system of an
 * application, for example COMSOL 6.4 in batch mode. Refer to the module doc of
 * `dcm_oracle::journal_import` for the full procedure.
 *
 * The shim defines the complete constructor `dimension_system::dimension_system(void*,
 * DCM_MEMORY_FUNCTIONS*)`. The dynamic linker binds the calls of the application to this
 * definition, because LD_PRELOAD puts the shim before all other libraries. The shim calls the
 * constructor of the original library, and then `dimension_system::journal_by_name(name,
 * options, 0)` on the new system. Thus the journal holds each call after the constructor.
 *
 * Make it with:
 *   cc -shared -fPIC -O2 -Wall -Wextra -o libdcmjournal.so comsol_journal_shim.c -ldl
 *
 * The environment variables:
 *   DCM_JOURNAL          The start of the file names (necessary). The journal of the system
 *                        number N (0, 1, ...) goes to "$DCM_JOURNAL.N.jou".
 *   DCM_JOURNAL_OPTIONS  The DCM_journal_options bits. The preset value is 1 (DCM_JOU_OPT_ON).
 *                        The value 3 adds the transmit sections (DCM_JOU_OPT_XMIT).
 *   DCM_JOURNAL_LIBRARY  The name or the path of the original library. The preset value is
 *                        "libdcu2d.so". The shim does not load it: it must be in the process.
 *
 * The shim writes one line to stderr for each journal. If a variable or a symbol is missing,
 * it writes the cause to stderr and stops the process with abort().
 */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>

/* The mangled names of the two methods of the original library. */
#define CONSTRUCTOR "_ZN16dimension_systemC1EPvP20DCM_MEMORY_FUNCTIONS"
#define JOURNAL_BY_NAME "_ZN16dimension_system15journal_by_nameEPKcji"

typedef void (*constructor_fn)(void *self, void *application, void *memory);
typedef int (*journal_by_name_fn)(void *self, const char *name, unsigned options, int n);

/* The number of the next dimension system. */
static int next_system;

/* Write the cause of a problem to stderr, and stop the process. */
static void stop(const char *cause, const char *detail) {
    fprintf(stderr, "dcm journal shim: %s: %s\n", cause, detail ? detail : "(no detail)");
    abort();
}

/* Find a symbol in the original library, which the process loaded before this call. */
static void *original_symbol(const char *symbol) {
    const char *library = getenv("DCM_JOURNAL_LIBRARY");
    if (library == NULL || library[0] == '\0') {
        library = "libdcu2d.so";
    }
    void *handle = dlopen(library, RTLD_NOW | RTLD_NOLOAD);
    if (handle == NULL) {
        stop("the original library is not in the process (set DCM_JOURNAL_LIBRARY)", dlerror());
    }
    void *address = dlsym(handle, symbol);
    if (address == NULL) {
        stop("the original library has no symbol " CONSTRUCTOR " or " JOURNAL_BY_NAME, dlerror());
    }
    return address;
}

/* The complete constructor: the constructor of the original library, then the journal. */
void _ZN16dimension_systemC1EPvP20DCM_MEMORY_FUNCTIONS(void *self, void *application, void *memory) {
    constructor_fn constructor = (constructor_fn)original_symbol(CONSTRUCTOR);
    journal_by_name_fn journal_by_name = (journal_by_name_fn)original_symbol(JOURNAL_BY_NAME);
    const char *base = getenv("DCM_JOURNAL");
    if (base == NULL || base[0] == '\0') {
        stop("set DCM_JOURNAL to the start of the journal file names", NULL);
    }
    const char *text = getenv("DCM_JOURNAL_OPTIONS");
    unsigned options = 1;
    if (text != NULL && text[0] != '\0') {
        char *end = NULL;
        unsigned long value = strtoul(text, &end, 0);
        if (end == text || *end != '\0' || value > 0xffffffffUL) {
            stop("DCM_JOURNAL_OPTIONS is not an unsigned integer", text);
        }
        options = (unsigned)value;
    }
    constructor(self, application, memory);
    int number = __atomic_fetch_add(&next_system, 1, __ATOMIC_SEQ_CST);
    char name[4096];
    int length = snprintf(name, sizeof name, "%s.%d.jou", base, number);
    if (length < 0 || (size_t)length >= sizeof name) {
        stop("the journal file name is too long", base);
    }
    int result = journal_by_name(self, name, options, 0);
    fprintf(stderr, "dcm journal shim: system %d at %p: journal_by_name(\"%s\", %u, 0) = %d\n", number,
            self, name, options, result);
}

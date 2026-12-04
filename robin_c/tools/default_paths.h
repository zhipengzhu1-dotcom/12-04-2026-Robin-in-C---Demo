/* default_paths.h - defaults shared by pmxgen and pmx_verify, relative to the robin_c folder
   (build.bat runs both tools from there). */
#ifndef DEFAULT_PATHS_H
#define DEFAULT_PATHS_H

/* The model folder next to robin_c, whose name is the Chinese word for "robin" (U+77E5 U+66F4
   U+9E1F), written as UTF-8 octal escapes so that this source file stays ASCII. */
#define PMX_DEFAULT_INPUT_DIR "../\347\237\245\346\233\264\351\270\237"

#define PMX_DEFAULT_GENERATED_DIR "generated"
#define PMX_DEFAULT_OUTPUT_DIR "build/out"
#define PMX_DEFAULT_CATALOG_NAME "robin"

#endif /* DEFAULT_PATHS_H */

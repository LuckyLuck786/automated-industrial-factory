/*
 * third_party.c - single translation unit holding the implementations of the
 * header-only libraries (compiled without the project's warning flags).
 *   cgltf            glTF 2.0 parsing
 *   stb_image        PNG decoding for embedded textures
 *   stb_image_write  PNG screenshots
 *   stb_truetype     font rasterisation for the interface
 */
#define CGLTF_IMPLEMENTATION
#include "cgltf.h"

#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_PNG
#define STBI_ONLY_JPEG
#include "stb_image.h"

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"

#define STB_TRUETYPE_IMPLEMENTATION
#include "stb_truetype.h"

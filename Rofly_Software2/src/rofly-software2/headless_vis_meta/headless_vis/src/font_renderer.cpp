#include "headless_vis/font_renderer.h"
#include <freetype/ftoutln.h>

FontRenderer::FontRenderer() : is_initialized_(false) {
  if (FT_Init_FreeType(&library_)) {
    throw std::runtime_error("Could not initialize FreeType library");
  }
}

FontRenderer::~FontRenderer() {
  if (is_initialized_) {
    FT_Done_Face(face_);
  }
  FT_Done_FreeType(library_);
}

bool FontRenderer::initialize(const std::string &font_path) {
  if (FT_New_Face(library_, font_path.c_str(), 0, &face_)) {
    return false;
  }
  is_initialized_ = true;
  return true;
}

bool FontRenderer::initializeFromMemory(const unsigned char *font_data,
                                        size_t size) {
  if (FT_New_Memory_Face(library_, font_data, static_cast<FT_Long>(size), 0,
                         &face_)) {
    return false;
  }
  is_initialized_ = true;
  return true;
}

void FontRenderer::renderText(cv::Mat &img, const std::string &text, int x,
                              int y, int font_size, const cv::Scalar &color) {
  if (!is_initialized_)
    return;

  FT_Set_Pixel_Sizes(face_, 0, font_size);

  int pen_x = x;
  int pen_y = y;

  // Convert UTF-8 string to wstring
  std::wstring wtext;
  wtext.reserve(text.size());
  for (size_t i = 0; i < text.size();) {
    unsigned char c = text[i];
    if (c < 0x80) { // ASCII
      wtext.push_back(c);
      i++;
    } else if (c < 0xE0) { // 2-byte UTF-8
      wtext.push_back(((c & 0x1F) << 6) | (text[i + 1] & 0x3F));
      i += 2;
    } else { // 3-byte UTF-8
      wtext.push_back(((c & 0x0F) << 12) | ((text[i + 1] & 0x3F) << 6) |
                      (text[i + 2] & 0x3F));
      i += 3;
    }
  }

  // Iterate over wide characters instead of bytes
  for (wchar_t c : wtext) {
    // Load glyph with Unicode character code and normal rendering
    if (FT_Load_Char(face_, static_cast<FT_ULong>(c), FT_LOAD_NO_BITMAP))
      continue;

    // Make the outline bold
    FT_Outline_Embolden(&face_->glyph->outline,
                        1 << 7); // Strength of bold effect

    // Render the glyph
    if (FT_Render_Glyph(face_->glyph, FT_RENDER_MODE_NORMAL))
      continue;

    FT_GlyphSlot slot = face_->glyph;
    FT_Bitmap &bitmap = slot->bitmap;

    for (unsigned int row = 0; row < bitmap.rows; row++) {
      for (unsigned int col = 0; col < bitmap.width; col++) {
        int pixel_x = pen_x + col + slot->bitmap_left;
        int pixel_y = pen_y - slot->bitmap_top + row;

        if (pixel_x >= 0 && pixel_x < img.cols && pixel_y >= 0 &&
            pixel_y < img.rows) {
          unsigned char value = bitmap.buffer[row * bitmap.width + col];
          if (value > 0) {
            cv::Vec3b &pixel = img.at<cv::Vec3b>(pixel_y, pixel_x);
            // Blend the color based on the alpha value
            float alpha = value / 255.0f;
            pixel[0] = (uchar)(pixel[0] * (1 - alpha) + color[0] * alpha);
            pixel[1] = (uchar)(pixel[1] * (1 - alpha) + color[1] * alpha);
            pixel[2] = (uchar)(pixel[2] * (1 - alpha) + color[2] * alpha);
          }
        }
      }
    }
    pen_x += slot->advance.x >> 6;
  }
}
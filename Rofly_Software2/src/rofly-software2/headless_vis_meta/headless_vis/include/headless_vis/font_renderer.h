/*
 * @Brief: The font_renderer.h file defines the FontRenderer class, which allows rendering text onto OpenCV cv::Mat images using the FreeType library. This class provides functionality to load TrueType fonts either from a file or from memory and render text with customizable font sizes and colors.
 * @Author: Baozhe ZHANG 
 * @Date: 2025-01-13 18:09:16 
 * @Last Modified by:   Baozhe ZHANG 
 * @Last Modified time: 2025-01-13 18:09:16 
 */

#pragma once

#include <ft2build.h>
#include FT_FREETYPE_H
#include <opencv2/opencv.hpp>
#include <string>

/**
 * @class FontRenderer
 * @brief A class for rendering text onto OpenCV images using the FreeType library.
 *
 * The FontRenderer class allows for initializing a FreeType font from a file 
 * or from memory and rendering text directly onto OpenCV `cv::Mat` images. 
 * It supports custom font sizes and colors.
 */
class FontRenderer {
public:
  /**
   * @brief Constructor for the FontRenderer class.
   *
   * Initializes the FreeType library and sets up internal state.
   */
  FontRenderer();

  /**
   * @brief Destructor for the FontRenderer class.
   *
   * Releases resources used by the FreeType library and font face.
   */
  ~FontRenderer();

  /**
   * @brief Initializes the FontRenderer with a font file.
   *
   * Loads a font file and prepares it for rendering.
   *
   * @param font_path Path to the TrueType font (.ttf) file.
   * @return true if the font was successfully loaded; false otherwise.
   */
  bool initialize(const std::string &font_path);

  /**
   * @brief Initializes the FontRenderer with font data in memory.
   *
   * Loads a font from memory and prepares it for rendering.
   *
   * @param font_data Pointer to the font data in memory.
   * @param size Size of the font data in bytes.
   * @return true if the font was successfully loaded; false otherwise.
   */
  bool initializeFromMemory(const unsigned char* font_data, size_t size);

  /**
   * @brief Renders text onto an OpenCV image.
   *
   * Draws the specified text on the given image at the specified position, font size, 
   * and color using the initialized font.
   *
   * @param img The OpenCV image (`cv::Mat`) onto which the text will be rendered.
   * @param text The text to render.
   * @param x The x-coordinate of the text's starting position.
   * @param y The y-coordinate of the text's baseline position.
   * @param font_size The font size to use for rendering the text.
   * @param color The color of the text, specified as an OpenCV `cv::Scalar` (BGR format).
   */
  void renderText(cv::Mat &img, const std::string &text, int x, int y,
                  int font_size, const cv::Scalar &color);

private:
  FT_Library library_; ///< FreeType library handle.
  FT_Face face_;       ///< FreeType font face handle.
  bool is_initialized_; ///< Indicates whether the FontRenderer is properly initialized.
};

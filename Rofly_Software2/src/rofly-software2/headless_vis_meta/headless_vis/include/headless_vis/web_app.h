#pragma once


struct WebApp {

  static constexpr const char* formatted_src = 
"<!-- index.html -->\n"
"<!DOCTYPE html>\n"
"<html lang=\"en\">\n"
"  <head>\n"
"    <meta charset=\"UTF-8\" />\n"
// "    <meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0\" />\n"
"    <title>RoFly Visualization</title>\n"
"    <style>\n"
"      body {{\n"
"        margin: 0; /* Remove any default body margin */\n"
// "        overflow: scroll; \n"
"        background-color: #000;\n"
"      }}\n"
"      .class-image {{\n"
// "        width: 100%; /* Full viewport width */\n"
// "        height: auto; /* Full viewport height */\n"
// // "        object-fit: fill; /* Scale the image to maintain aspect ratio */\n"
// // "        position: absolute;\n"
// // "        top: 0;\n"
// // "        left: 0;\n"
// "        margin: 0;\n"
// "        padding: 0;\n"
"max-width: 100%; max-height: 100%; bottom: 0; left: 0; margin: auto; overflow: auto; position: fixed; right: 0; top: 0; -o-object-fit: contain; object-fit: contain;"
"      }}\n"
"    </style>\n"
"  </head>\n"
"  <body>\n"
"    <img class=\"class-image\" src=\"http://{}:8080/visualization\" />\n"
"  </body>\n"
"</html>";

}; // struct WebApp
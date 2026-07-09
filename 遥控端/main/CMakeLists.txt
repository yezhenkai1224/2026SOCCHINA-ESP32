idf_component_register(SRCS                         
                        "main.c" 
                        "espnow_sr.c"
                        "st7701s.c"  
                        "gt911.c"
                        "lvgl_interface.c"
                        "screens/ui_Home.c" "screens/ui_Status.c" "screens/ui_Receive.c" "screens/ui_Offscreen.c" "screens/ui_ESPNOW.c"
                        "ui.c"
                        "ui_events.c"
                        "components/ui_comp_hook.c"
                        "ui_helpers.c"
                        "images/ui_img_ai1_png.c" "images/ui_img_settings02_png.c" "images/ui_img_message_png.c" "images/ui_img_624368665.c" "images/ui_img_1946374147.c" "images/ui_img_742136671.c" "images/ui_img_1847926416.c" "images/ui_img_560474925.c"
                        "fonts/ui_font_FSGB2312.c"
                        
                    INCLUDE_DIRS ".")

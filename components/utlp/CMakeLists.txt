# UTLP protocol core — portable C, no ESP-IDF coupling beyond the
# extern utlp_phy_* hooks (provided by the cc1101 component).
idf_component_register(
    SRCS "src/utlp_router.c"
    INCLUDE_DIRS "include"
)

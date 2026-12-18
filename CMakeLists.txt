# SPDX-License-Identifier: MIT

# トラックボール（右手）は中央側なので、中央側のビルドだけに入れる
if ((NOT CONFIG_ZMK_SPLIT) OR CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
  target_include_directories(app PRIVATE include)
  target_sources_ifdef(CONFIG_ZMK_BEHAVIOR_PMW3610_CPI app PRIVATE src/behaviors/behavior_pmw3610_cpi.c)
endif()

// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>

#include "umeonigiri_webnav/map_store.hpp"

namespace umeonigiri_webnav {
namespace {

TEST(MapStore, AcceptsOrdinaryNames) {
  EXPECT_TRUE(IsValidMapName("warehouse"));
  EXPECT_TRUE(IsValidMapName("warehouse_20261118-110000"));
  EXPECT_TRUE(IsValidMapName("map-1"));
  EXPECT_TRUE(IsValidMapName("A"));
}

TEST(MapStore, RejectsTraversal) {
  EXPECT_FALSE(IsValidMapName(".."));
  EXPECT_FALSE(IsValidMapName("../etc/passwd"));
  EXPECT_FALSE(IsValidMapName("a/b"));
  EXPECT_FALSE(IsValidMapName("a\\b"));
}

TEST(MapStore, RejectsEmptyAndTooLongNames) {
  EXPECT_FALSE(IsValidMapName(""));
  EXPECT_FALSE(IsValidMapName(std::string(65, 'a')));
  EXPECT_TRUE(IsValidMapName(std::string(64, 'a')));
}

TEST(MapStore, RejectsSpacesAndDots) {
  EXPECT_FALSE(IsValidMapName("my map"));
  EXPECT_FALSE(IsValidMapName("my.map"));
  EXPECT_FALSE(IsValidMapName(".hidden"));
}

TEST(MapStore, DefaultNameCombinesWorldAndTimestamp) {
  EXPECT_EQ(DefaultMapName("warehouse", "20261118-110000"),
            "warehouse_20261118-110000");
}

TEST(MapStore, DefaultNameFallsBackWhenWorldIsUnusable) {
  EXPECT_EQ(DefaultMapName("my world", "20261118-110000"), "map_20261118-110000");
  EXPECT_EQ(DefaultMapName("", "20261118-110000"), "map_20261118-110000");
}

TEST(MapStore, ListsMapStemsSortedAndIgnoresOtherFiles) {
  const auto dir = std::filesystem::temp_directory_path() /
                   ("meister_map_store_test_" +
                    std::string(testing::UnitTest::GetInstance()->current_test_info()->name()));
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  for (const char* name : {"b_second.yaml", "a_first.yaml", "notes.txt"}) {
    std::ofstream(dir / name) << "x";
  }
  const auto maps = ListMapNames(dir.string());
  ASSERT_EQ(maps.size(), 2u);
  EXPECT_EQ(maps[0], "a_first");
  EXPECT_EQ(maps[1], "b_second");
  std::filesystem::remove_all(dir);
}

TEST(MapStore, ListsNothingWhenDirectoryIsMissing) {
  EXPECT_TRUE(ListMapNames("/nonexistent/meister/maps").empty());
}

TEST(MapStore, NameOrDefaultKeepsRequestedName) {
  EXPECT_EQ(MapNameOrDefault("lab", "warehouse", "20261118-110000"), "lab");
}

TEST(MapStore, NameOrDefaultFillsTheEmptyCase) {
  EXPECT_EQ(MapNameOrDefault("", "warehouse", "20261118-110000"),
            "warehouse_20261118-110000");
  EXPECT_EQ(MapNameOrDefault("", "", "20261118-110000"), "map_20261118-110000");
}

TEST(MapStore, DeleteRemovesYamlAndBothImageFormats) {
  const auto dir =
      std::filesystem::temp_directory_path() /
      ("meister_map_delete_test_" +
       std::string(testing::UnitTest::GetInstance()->current_test_info()->name()));
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  for (const char* name : {"warehouse.yaml", "warehouse.png", "warehouse.pgm",
                           "keep.yaml"}) {
    std::ofstream(dir / name) << "x";
  }

  EXPECT_EQ(DeleteMapFiles(dir.string(), "warehouse"), "");
  EXPECT_FALSE(std::filesystem::exists(dir / "warehouse.yaml"));
  EXPECT_FALSE(std::filesystem::exists(dir / "warehouse.png"));
  EXPECT_FALSE(std::filesystem::exists(dir / "warehouse.pgm"));
  EXPECT_TRUE(std::filesystem::exists(dir / "keep.yaml"));

  EXPECT_EQ(DeleteMapFiles(dir.string(), "warehouse"), "");

  std::filesystem::remove_all(dir);
}

TEST(MapStore, DeleteRejectsUnsafeNames) {
  EXPECT_FALSE(DeleteMapFiles("/tmp", "../etc/passwd").empty());
  EXPECT_FALSE(DeleteMapFiles("/tmp", "a/b").empty());
  EXPECT_FALSE(DeleteMapFiles("/tmp", "").empty());
}

TEST(MapStore, DefaultNameCapsAt64Chars) {
  const std::string long_world(60, 'w');
  const std::string name = DefaultMapName(long_world, "20261118-110000");
  EXPECT_LE(name.size(), 64u);
  EXPECT_TRUE(IsValidMapName(name));
}

TEST(MapStore, MergedListUnionsUserAndBuiltinWithoutDuplicates) {
  const auto base =
      std::filesystem::temp_directory_path() /
      ("meister_map_merged_test_" +
       std::string(testing::UnitTest::GetInstance()->current_test_info()->name()));
  std::filesystem::remove_all(base);
  const auto user_dir = base / "user";
  const auto builtin_dir = base / "builtin";
  std::filesystem::create_directories(user_dir);
  std::filesystem::create_directories(builtin_dir);
  for (const char* name : {"nav_world.yaml", "user_lab.yaml"}) {
    std::ofstream(user_dir / name) << "x";
  }
  for (const char* name : {"nav_world.yaml", "maze_builtin.yaml"}) {
    std::ofstream(builtin_dir / name) << "x";
  }

  const auto maps = ListMapNamesMerged(user_dir.string(), builtin_dir.string());
  ASSERT_EQ(maps.size(), 3u);
  EXPECT_EQ(maps[0], "maze_builtin");
  EXPECT_EQ(maps[1], "nav_world");
  EXPECT_EQ(maps[2], "user_lab");

  std::filesystem::remove_all(base);
}

TEST(MapStore, MapExistsInDirChecksYamlAndRejectsTraversal) {
  const auto dir =
      std::filesystem::temp_directory_path() /
      ("meister_map_exists_test_" +
       std::string(testing::UnitTest::GetInstance()->current_test_info()->name()));
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  std::ofstream(dir / "lab.yaml") << "x";

  EXPECT_TRUE(MapExistsInDir(dir.string(), "lab"));
  EXPECT_FALSE(MapExistsInDir(dir.string(), "missing"));
  EXPECT_FALSE(MapExistsInDir(dir.string(), "../etc/passwd"));
  std::filesystem::remove_all(dir);
}

TEST(MapStore, DefaultMapsDirUsesEnvironmentOverride) {
  const char* previous = std::getenv("MEISTER_MAPS_DIR");
  const std::string saved = previous ? previous : "";
  const bool had_previous = (previous != nullptr);

  setenv("MEISTER_MAPS_DIR", "/tmp/meister_custom_maps", 1);
  EXPECT_EQ(DefaultMapsDir(), "/tmp/meister_custom_maps");

  if (had_previous) {
    setenv("MEISTER_MAPS_DIR", saved.c_str(), 1);
  } else {
    unsetenv("MEISTER_MAPS_DIR");
  }
  EXPECT_FALSE(DefaultMapsDir().empty());
}

}  // namespace
}  // namespace umeonigiri_webnav

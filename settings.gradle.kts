pluginManagement {
    repositories {
        google()
        mavenCentral()
        gradlePluginPortal()
    }
}

dependencyResolutionManagement {
    repositoriesMode.set(RepositoriesMode.FAIL_ON_PROJECT_REPOS)
    repositories {
        google()
        mavenCentral()
    }
}

rootProject.name = "phonepose"

/** Plain Kotlin: geometry, IMU, floor odometry, mapping. Runs on the desktop, so recorded walks replay there. */
include(":pose-core")

/** The phone's sensors and camera feeding pose-core, and the pose API an app talks to. */
include(":pose-android")

/** Machine vision on LiteRT: object detection, monocular depth, and placing what is seen on the floor. */
include(":pose-vision")

plugins {
    id("com.android.library") version "8.7.3" apply false
    id("org.jetbrains.kotlin.android") version "2.3.21" apply false
    id("org.jetbrains.kotlin.jvm") version "2.3.21" apply false
}

/**
 * Every module publishes as com.mkryuchkov.pose:<module>:<version>. An app either builds against
 * this checkout directly — `includeBuild` in its settings, which Gradle substitutes for those
 * coordinates — or against a published copy: `./gradlew publishToMavenLocal`, or a Maven
 * repository passed as `-PposeRepo=<url>` (with `poseRepoUser` / `poseRepoPassword` if it wants
 * them). See README.md.
 */
allprojects {
    group = "com.mkryuchkov.pose"
    version = "0.2.0"
}

subprojects {
    plugins.withId("maven-publish") {
        extensions.configure<PublishingExtension> {
            repositories {
                val url = findProperty("poseRepo") as String? ?: return@repositories
                maven {
                    name = "pose"
                    setUrl(url)
                    (findProperty("poseRepoUser") as String?)?.let { user ->
                        credentials {
                            username = user
                            password = findProperty("poseRepoPassword") as String?
                        }
                    }
                }
            }
        }
    }
}

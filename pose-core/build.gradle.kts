plugins {
    id("org.jetbrains.kotlin.jvm")
    `java-library`
    `maven-publish`
}

java {
    sourceCompatibility = JavaVersion.VERSION_17
    targetCompatibility = JavaVersion.VERSION_17
    withSourcesJar()
}

kotlin {
    compilerOptions {
        jvmTarget.set(org.jetbrains.kotlin.gradle.dsl.JvmTarget.JVM_17)
    }
}

dependencies {
    testImplementation("junit:junit:4.13.2")
}

tasks.test {
    // Recorded walks for FloorOdometryTakeTest and GaitRhythmTest; they skip themselves when unset.
    environment("POSE_TAKES", System.getenv("POSE_TAKES") ?: "")
    environment("POSE_DUMP", System.getenv("POSE_DUMP") ?: "")
    maxHeapSize = "2g"
    testLogging { showStandardStreams = true }
}

publishing {
    publications {
        create<MavenPublication>("release") {
            from(components["java"])
        }
    }
}

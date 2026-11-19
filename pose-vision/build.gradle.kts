import java.net.URI
import java.security.MessageDigest

plugins {
    id("com.android.library")
    id("org.jetbrains.kotlin.android")
    `maven-publish`
}

/**
 * The models ship inside the library, and so inside the APK of any app using it, so that clearing
 * the app's data or cache — which a user can do at any time — never takes them away. They are
 * tens of megabytes, so they are not committed: this
 * fetches each once into .model/ (gitignored), checks it is exactly the file expected, and hands
 * them to the build as generated assets. Stored uncompressed (see noCompress) so that they can be
 * memory-mapped in place.
 */
abstract class FetchModels : DefaultTask() {
    /** Asset name to "url sha256". */
    @get:Input abstract val models: MapProperty<String, String>
    @get:Internal abstract val cacheDir: DirectoryProperty
    @get:OutputDirectory abstract val outputDir: DirectoryProperty

    @TaskAction
    fun fetch() {
        val out = outputDir.get().asFile
        out.mkdirs()
        for ((name, source) in models.get()) {
            val (url, sha256) = source.split(" ")
            val cached = File(cacheDir.get().asFile, name)
            if (!cached.isFile || digest(cached) != sha256) {
                logger.lifecycle("Downloading $name from $url")
                cached.parentFile.mkdirs()
                val partial = File(cached.parentFile, cached.name + ".part")
                URI(url).toURL().openStream().use { input -> partial.outputStream().use { input.copyTo(it) } }
                val got = digest(partial)
                if (got != sha256) {
                    partial.delete()
                    throw GradleException("$name checksum mismatch: expected $sha256, got $got")
                }
                partial.renameTo(cached)
            }
            cached.copyTo(File(out, name), overwrite = true)
        }
    }

    private fun digest(file: File): String {
        val md = MessageDigest.getInstance("SHA-256")
        file.inputStream().use { input ->
            val buffer = ByteArray(1 shl 16)
            while (true) {
                val n = input.read(buffer)
                if (n < 0) break
                md.update(buffer, 0, n)
            }
        }
        return md.digest().joinToString("") { "%02x".format(it) }
    }
}

val fetchModels = tasks.register<FetchModels>("fetchModels") {
    // MiDaS v2.1 small, fp16, 256x256: monocular depth. The LiteRT community build.
    models.put(
        "depth.tflite",
        "https://huggingface.co/litert-community/MiDaS-small/resolve/main/midas_small_256_fp16.tflite " +
            "bec9bce704789e504ec306196fcb0aabe90fd25c2b9d7db382339741950890ca",
    )
    // RF-DETR Nano, fp16, 384x384, COCO: object detection, in two graphs — see Detector.
    // Apache-2.0, from Roboflow; the LiteRT community conversion, pinned to a revision.
    val detr = "https://huggingface.co/litert-community/RF-DETR-Nano-LiteRT/resolve/de052d53117ab26ccae6718713628ab6fe1683c5"
    models.put("detect_a.tflite", "$detr/rfdetr_graphA_fp16.tflite de71a9c0c3fb2e1c617f3a79b2ce3541ea33b7ceb9bd5e7edd752b067efe33a1")
    models.put("detect_b.tflite", "$detr/rfdetr_graphB_fp16.tflite ced9a6b29f8196c6d66c9864a11f4fd2d7e23bb5ab2d0d83f49101f85321fc86")
    cacheDir.set(rootProject.layout.projectDirectory.dir(".model"))
    outputDir.set(layout.buildDirectory.dir("generated/models"))
}

android {
    namespace = "com.mkryuchkov.pose.vision"
    compileSdk = 35

    defaultConfig {
        minSdk = 26
        consumerProguardFiles("consumer-rules.pro")
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }

    androidResources {
        // A compressed model cannot be memory-mapped, and LiteRT wants to map it. The app that
        // packages this library must say the same: see README.md.
        noCompress += "tflite"
    }

    publishing {
        singleVariant("release") {
            withSourcesJar()
        }
    }
}

kotlin {
    compilerOptions {
        jvmTarget.set(org.jetbrains.kotlin.gradle.dsl.JvmTarget.JVM_17)
    }
}

androidComponents {
    onVariants { variant ->
        variant.sources.assets?.addGeneratedSourceDirectory(fetchModels, FetchModels::outputDir)
    }
}

dependencies {
    api(project(":pose-core"))

    // LiteRT (the TFLite rebrand): the classic Interpreter for depth, and CompiledModel — with
    // its GPU accelerator, which litert-gpu now carries — for object detection.
    api("com.google.ai.edge.litert:litert:2.3.2")
    implementation("com.google.ai.edge.litert:litert-gpu:2.3.2")

    testImplementation("junit:junit:4.13.2")
}

publishing {
    publications {
        create<MavenPublication>("release") {
            afterEvaluate { from(components["release"]) }
        }
    }
}

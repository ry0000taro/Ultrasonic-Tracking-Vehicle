package vehicle

/** 台車の表示モード。文字列は STM32 の telemetry.c が出すものと同じ。 */
enum class Mode(val code: String, val label: String) {
    STOP("STOP", "停止中"),
    FOLLOW("FOLLOW", "追従中"),
    OBST("OBST", "追従中(障害物で停止)"),
    LOST("LOST", "停止中(見失い)"),
    EMERG("EMERG", "停止中(緊急停止)"),
    UNKNOWN("?", "不明"),
}

/**
 * 台車から届いた、ある時点の状態。
 * 距離の並びはセンサ番号順: 0:外側左 1:内側左 2:内側右 3:外側右。検出なしは null。
 */
data class VehicleState(
    val mode: Mode,
    val distMm: List<Int?>,
    val estimated: Boolean,
    val thetaMrad: Int,
    val speedLeft: Int,
    val speedRight: Int,
) {
    /** 向き θ [rad]。正は対象が右にいる(atan2(x, y))。 */
    val thetaRad: Float get() = thetaMrad / 1000f
}

/** 画面が見る状態。VehicleModel が更新する。 */
data class UiState(
    /** 最後に受け取れた状態。まだ何も受け取っていなければ null。 */
    val vehicle: VehicleState? = null,
    /** 最近(staleMs 以内)に受信できているか。false なら通信途絶。 */
    val connected: Boolean = false,
    /** 正しく解析できた行の数。 */
    val okCount: Int = 0,
    /** `$` で始まるのに、形式かチェックサムが合わず捨てた行の数。 */
    val badCount: Int = 0,
)

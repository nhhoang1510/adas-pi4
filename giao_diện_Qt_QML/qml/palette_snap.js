.pragma library
// Every pixel of the canvas to the nearest of `cols` (QML colors), or clear: anti-aliased
// drawing with crisp edges that still follow the true outline. Blended mid tones smear on
// the TN panel (see SignIcon.snapToPalette, the original of this). Repainted as one-row runs
// of fillRect on whole pixels (putImageData does not replace the content on this Qt version).
function snap(ctx, w, h, cols) {
    var rgb = [], css = []
    for (var m = 0; m < cols.length; ++m) {
        var q = [Math.round(cols[m].r * 255), Math.round(cols[m].g * 255), Math.round(cols[m].b * 255)]
        rgb.push(q); css.push("rgb(" + q[0] + "," + q[1] + "," + q[2] + ")")
    }
    ctx.resetTransform()
    w = Math.round(w); h = Math.round(h)
    var d = ctx.getImageData(0, 0, w, h).data
    var idx = new Array(w * h)
    for (var i = 0; i < w * h; ++i) {
        var p = i * 4
        if (d[p + 3] < 128) { idx[i] = -1; continue }
        var best = 0, bd = 1e9
        for (var n = 0; n < rgb.length; ++n) {
            var dr = d[p] - rgb[n][0], dg = d[p + 1] - rgb[n][1], db = d[p + 2] - rgb[n][2]
            var e = dr * dr + dg * dg + db * db
            if (e < bd) { bd = e; best = n }
        }
        idx[i] = best
    }
    ctx.clearRect(0, 0, w, h)
    for (var y = 0; y < h; ++y) {
        var x = 0
        while (x < w) {
            var c = idx[y * w + x], x1 = x + 1
            while (x1 < w && idx[y * w + x1] === c) ++x1
            if (c >= 0) { ctx.fillStyle = css[c]; ctx.fillRect(x, y, x1 - x, 1) }
            x = x1
        }
    }
}

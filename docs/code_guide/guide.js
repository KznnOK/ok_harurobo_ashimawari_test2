(function () {
  const PY_KEYWORDS = new Set([
    "def", "class", "return", "if", "elif", "else", "for", "while", "in",
    "not", "and", "or", "is", "import", "from", "as", "try", "except",
    "finally", "with", "pass", "break", "continue", "raise", "lambda",
    "True", "False", "None"
  ]);

  const PY_TYPES = new Set([
    "int", "float", "str", "bool", "list", "dict", "tuple", "set", "Optional",
    "List", "Dict", "Node", "Twist", "Joy", "Float64", "Int32", "String",
    "Empty", "Bool", "Float64MultiArray", "LaunchDescription",
    "DeclareLaunchArgument", "IfCondition", "LaunchConfiguration",
    "HeadingController", "OmniKinematics", "ImuSample", "WheelDiagState",
    "CanDiagWorker", "ValueError", "CanError"
  ]);

  function escapeHtml(str) {
    return str.replace(/&/g, "&amp;").replace(/</g, "&lt;").replace(/>/g, "&gt;");
  }

  function dedentLines(codeLines) {
    let minIndent = Infinity;
    for (const [, text] of codeLines) {
      if (text.trim().length === 0) continue;
      const m = text.match(/^(\s*)/);
      if (m && m[1].length < minIndent) {
        minIndent = m[1].length;
      }
    }
    if (!isFinite(minIndent) || minIndent === 0) return codeLines;
    return codeLines.map(([ln, text]) => [ln, text.slice(minIndent)]);
  }

  function highlightPythonLine(line) {
    const tokenRe = /(#.*$)|('(?:\\.|[^'\\])*'|"(?:\\.|[^"\\])*")|(\b0x[0-9a-fA-F]+\b|\b\d+(?:\.\d+)?\b)|(\b[A-Za-z_][A-Za-z0-9_]*\b)/g;
    let out = "";
    let last = 0;
    let match;

    while ((match = tokenRe.exec(line)) !== null) {
      if (match.index > last) {
        out += escapeHtml(line.slice(last, match.index));
      }
      const [full, comment, strLit, numLit, ident] = match;
      if (comment) {
        out += `<span class="tok-com">${escapeHtml(comment)}</span>`;
      } else if (strLit) {
        out += `<span class="tok-str">${escapeHtml(strLit)}</span>`;
      } else if (numLit) {
        out += `<span class="tok-num">${escapeHtml(numLit)}</span>`;
      } else if (ident) {
        const after = line.slice(tokenRe.lastIndex);
        if (PY_KEYWORDS.has(ident)) {
          out += `<span class="tok-kw">${escapeHtml(ident)}</span>`;
        } else if (ident === "self") {
          out += `<span class="tok-self tok-clickable" data-ident="self">self</span>`;
        } else if (PY_TYPES.has(ident)) {
          out += `<span class="tok-type tok-clickable" data-ident="${escapeHtml(ident)}">${escapeHtml(ident)}</span>`;
        } else if (/^\s*\(/.test(after)) {
          out += `<span class="tok-fn tok-clickable" data-ident="${escapeHtml(ident)}">${escapeHtml(ident)}</span>`;
        } else {
          out += `<span class="tok-id tok-clickable" data-ident="${escapeHtml(ident)}">${escapeHtml(ident)}</span>`;
        }
      }
      last = tokenRe.lastIndex;
    }
    if (last < line.length) {
      out += escapeHtml(line.slice(last));
    }
    return out;
  }

  function highlightYamlLine(line) {
    const commentIdx = line.indexOf("#");
    const mainPart = commentIdx >= 0 ? line.slice(0, commentIdx) : line;
    const commentPart = commentIdx >= 0 ? line.slice(commentIdx) : "";

    const kvMatch = mainPart.match(/^(\s*)([A-Za-z0-9_.-]+)(\s*:\s*)(.*)$/);
    let out = "";
    if (kvMatch) {
      const [, indent, key, colon, val] = kvMatch;
      out += escapeHtml(indent);
      out += `<span class="tok-key tok-clickable" data-ident="${escapeHtml(key)}">${escapeHtml(key)}</span>`;
      out += escapeHtml(colon);
      out += highlightYamlValue(val);
    } else {
      out += highlightYamlValue(mainPart);
    }

    if (commentPart) {
      out += `<span class="tok-com">${escapeHtml(commentPart)}</span>`;
    }
    return out;
  }

  function highlightYamlValue(val) {
    const tokenRe = /('(?:\\.|[^'\\])*'|"(?:\\.|[^"\\])*")|(\b0x[0-9a-fA-F]+\b|\b-?\d+(?:\.\d+)?\b)|(\btrue\b|\bfalse\b)/g;
    let out = "";
    let last = 0;
    let match;
    while ((match = tokenRe.exec(val)) !== null) {
      if (match.index > last) {
        out += escapeHtml(val.slice(last, match.index));
      }
      const [, strLit, numLit, boolLit] = match;
      if (strLit) {
        out += `<span class="tok-str">${escapeHtml(strLit)}</span>`;
      } else if (numLit) {
        out += `<span class="tok-num">${escapeHtml(numLit)}</span>`;
      } else if (boolLit) {
        out += `<span class="tok-kw">${escapeHtml(boolLit)}</span>`;
      }
      last = tokenRe.lastIndex;
    }
    if (last < val.length) {
      out += escapeHtml(val.slice(last));
    }
    return out;
  }

  function renderCodeHtml(codeLines, lang) {
    const dedented = dedentLines(codeLines);
    return dedented.map(([ln, text]) => {
      const highlighted = lang === "yaml"
        ? highlightYamlLine(text)
        : highlightPythonLine(text);
      return `<span class="ln">${ln}</span>${highlighted}`;
    }).join("\n");
  }

  let pinnedIdent = null;
  let activeIdent = null;

  function applyIdentHighlight(container, ident, isPinned) {
    activeIdent = ident;
    const tokens = container.querySelectorAll(".tok-clickable[data-ident]");
    let count = 0;
    tokens.forEach(tok => {
      const hit = ident !== null && tok.dataset.ident === ident;
      tok.classList.toggle("tok-selected", hit);
      if (hit) count++;
    });

    const bar = container.querySelector("#ident-bar");
    if (!bar) return;
    if (ident === null) {
      bar.classList.remove("active");
      bar.innerHTML = `<span>変数名や関数名にカーソルを合わせると、同じ名前が使われている箇所をすべてハイライトします。クリックで固定できます。</span>`;
    } else {
      bar.classList.add("active");
      const modeLabel = isPinned ? "固定中" : "ホバー中";
      const clearHtml = isPinned
        ? `<button class="btn" type="button" id="clear-ident-btn">固定を解除</button>`
        : "";
      bar.innerHTML = `
        <span>${modeLabel}: <code>${escapeHtml(ident)}</code> / 表示中のコード内で ${count} 箇所</span>
        ${clearHtml}
      `;
      const clearBtn = bar.querySelector("#clear-ident-btn");
      if (clearBtn) {
        clearBtn.addEventListener("click", () => {
          pinnedIdent = null;
          applyIdentHighlight(container, null, false);
        });
      }
    }
  }

  function setupIdentClick(container) {
    container.addEventListener("mouseover", (ev) => {
      const tok = ev.target.closest(".tok-clickable[data-ident]");
      if (!tok) return;
      const ident = tok.dataset.ident;
      if (ident !== activeIdent) {
        applyIdentHighlight(container, ident, pinnedIdent === ident);
      }
    });

    container.addEventListener("mouseout", (ev) => {
      const tok = ev.target.closest(".tok-clickable[data-ident]");
      if (!tok) return;
      const related = ev.relatedTarget ? ev.relatedTarget.closest(".tok-clickable[data-ident]") : null;
      if (related && related.dataset.ident === tok.dataset.ident) return;
      if (pinnedIdent !== null) {
        applyIdentHighlight(container, pinnedIdent, true);
      } else {
        applyIdentHighlight(container, null, false);
      }
    });

    container.addEventListener("click", (ev) => {
      const tok = ev.target.closest(".tok-clickable[data-ident]");
      if (!tok) return;
      const ident = tok.dataset.ident;
      if (pinnedIdent === ident) {
        pinnedIdent = null;
        applyIdentHighlight(container, ident, false);
      } else {
        pinnedIdent = ident;
        applyIdentHighlight(container, ident, true);
      }
    });

    document.addEventListener("keydown", (ev) => {
      if (ev.key === "Escape" && (pinnedIdent !== null || activeIdent !== null)) {
        pinnedIdent = null;
        applyIdentHighlight(container, null, false);
      }
    });
  }

  function setupHeaderControls() {
    const toggleBtn = document.getElementById("theme-toggle");
    if (toggleBtn) {
      toggleBtn.addEventListener("click", () => {
        const root = document.documentElement;
        const current = root.getAttribute("data-theme");
        const prefersDark = window.matchMedia("(prefers-color-scheme: dark)").matches;
        const isDark = current ? current === "dark" : prefersDark;
        root.setAttribute("data-theme", isDark ? "light" : "dark");
      });
    }

    const collapseBtn = document.getElementById("toggle-left");
    const layout = document.querySelector(".layout");
    if (collapseBtn && layout) {
      collapseBtn.addEventListener("click", () => {
        const collapsed = layout.classList.toggle("left-collapsed");
        collapseBtn.textContent = collapsed ? "図を表示" : "図を隠す";
      });
    }
  }

  window.CodeGuide = {
    escapeHtml,
    renderCodeHtml,
    applyIdentHighlight,
    setupIdentClick,
    setupHeaderControls
  };
})();

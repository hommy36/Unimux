/*
 * unimux 文档交互层。
 *
 * 渐进式:文件缺失或执行失败时,页面仍按 doxygen 原生行为工作。
 * 不覆盖 doxygen 自带脚本的任何函数,只读 NAVTREE 与分片子索引,往 body 追加自己的节点。
 *
 *   1) 顶栏悬浮子菜单:与侧栏树同源(NAVTREE 顶层 + navtree.js 同款分片文件 core.js 等),
 *      所以展开的子项和侧栏一一对应,不硬编码任何页面清单;子项的子项按需懒加载。
 *   2) 窄屏抽屉:doxygen 自带页签在所有宽度都被隐藏,汉堡菜单会是空的,导航改由抽屉提供。
 *   3) 当前模块高亮:页面文件名精确匹配,匹配不到(类页/命名空间页/文件页)退回 #nav-path 面包屑。
 *   4) 搜索筛选下拉的选中态:doxygen 把选中标记写成 •,这里同步成 .is-selected 供 CSS 画单选点。
 */
(function () {
  'use strict';

  var doc = document;
  var OPEN_DELAY = 110;
  var CLOSE_DELAY = 220;

  /* ------------------------------------------------------------------ */
  /* 工具                                                                */
  /* ------------------------------------------------------------------ */

  function onReady(fn) {
    if (doc.readyState === 'loading') {
      doc.addEventListener('DOMContentLoaded', fn);
    } else {
      fn();
    }
  }

  function el(tag, cls) {
    var node = doc.createElement(tag);
    if (cls) node.className = cls;
    return node;
  }

  function fileOf(href) {
    if (!href) return '';
    var h = String(href);
    var cut = h.indexOf('?');
    if (cut >= 0) h = h.substring(0, cut);
    cut = h.indexOf('#');
    if (cut >= 0) h = h.substring(0, cut);
    return h.substring(h.lastIndexOf('/') + 1);
  }

  function hashOf(href) {
    var i = href ? String(href).indexOf('#') : -1;
    return i >= 0 ? String(href).substring(i) : '';
  }

  function currentFile() {
    var path = window.location.pathname || '';
    return path.substring(path.lastIndexOf('/') + 1).split('#')[0].split('?')[0];
  }

  var cachedRelPath = null;

  /* navtreedata.js 的 src 前缀就是 navtree.js 用的 relpath */
  function relPath() {
    if (cachedRelPath !== null) return cachedRelPath;
    var s = doc.querySelector('script[src$="navtreedata.js"]');
    var prefix = '';
    if (s) {
      var src = s.getAttribute('src') || '';
      var i = src.lastIndexOf('/');
      prefix = i >= 0 ? src.substring(0, i + 1) : '';
    }
    cachedRelPath = prefix;
    return prefix;
  }

  function resolveLink(link) {
    if (!link) return null;
    if (link.charAt(0) === '^') return link.substring(1);
    return relPath() + link;
  }

  function isCurrent(href) {
    if (!href) return false;
    if (fileOf(href) !== currentFile()) return false;
    var h = hashOf(href);
    return !h || h === (window.location.hash || '');
  }

  function varNameOf(key) {
    return key.substring(key.lastIndexOf('/') + 1).replace(/-/g, '_');
  }

  var indexCache = {};

  /* 与 navtree.js 的 getScript/getData 同一套规则:文件名 = key + '.js',变量名把 - 换成 _ */
  function loadIndex(key) {
    if (!key) return Promise.resolve(null);
    var name = varNameOf(key);
    if (window[name]) return Promise.resolve(window[name]);
    if (indexCache[key]) return indexCache[key];
    indexCache[key] = new Promise(function (resolve) {
      var s = doc.createElement('script');
      s.type = 'text/javascript';
      s.src = relPath() + key + '.js';
      s.onload = function () { resolve(window[name] || null); };
      s.onerror = function () { resolve(null); };
      doc.head.appendChild(s);
    });
    return indexCache[key];
  }

  /* node = [text, link, children];children 为 null / 数组 / 分片键字符串 */
  function childrenOf(node) {
    var data = node[2];
    if (data == null) return Promise.resolve(null);
    if (typeof data !== 'string') return Promise.resolve(data);
    return loadIndex(data).then(function (arr) {
      if (arr) node[2] = arr; /* 与 navtree.js 共享同一份数组,避免重复加载 */
      return arr || null;
    });
  }

  function isCoarsePointer() {
    return !!(window.matchMedia && window.matchMedia('(hover: none)').matches);
  }

  /* ------------------------------------------------------------------ */
  /* 子项渲染(悬浮菜单与抽屉共用)                                        */
  /* ------------------------------------------------------------------ */

  function collapseSiblings(item) {
    var parent = item.parentNode;
    if (!parent) return;
    Array.prototype.forEach.call(parent.children, function (sib) {
      if (sib === item || !sib.classList.contains('is-open')) return;
      sib.classList.remove('is-open');
      var toggle = sib.querySelector(':scope > .ux-menu-row .ux-menu-toggle');
      if (toggle) toggle.setAttribute('aria-expanded', 'false');
    });
  }

  /* flat:顶栏悬浮面板只展开一层,面板内部不再展开子项 */
  function buildItem(node, flat) {
    var li = el('li', 'ux-menu-item');
    var row = el('div', 'ux-menu-row');
    var text = node[0] || '';
    var href = resolveLink(node[1]);
    var link;

    if (href) {
      link = el('a', 'ux-menu-link');
      link.textContent = text;
      link.setAttribute('href', href);
      if (isCurrent(href)) link.classList.add('is-current');
    } else {
      link = el(flat ? 'span' : 'a', 'ux-menu-link ux-menu-link-nolink');
      link.textContent = text;
      if (!flat) link.setAttribute('href', 'javascript:void(0)');
    }
    row.appendChild(link);
    li.appendChild(row);

    if (flat || node[2] == null) return li;

    var toggle = el('button', 'ux-menu-toggle');
    toggle.type = 'button';
    toggle.setAttribute('aria-expanded', 'false');
    toggle.setAttribute('aria-label', '展开 ' + text);
    row.appendChild(toggle);

    var sub = el('div', 'ux-menu-sub');
    var inner = el('div', 'ux-menu-sub-inner');
    var list = el('ul', 'ux-menu-sublist');
    inner.appendChild(list);
    sub.appendChild(inner);
    li.appendChild(sub);

    var state = { loaded: false, loading: false };

    function expand() {
      if (li.classList.contains('is-open')) return;
      collapseSiblings(li);
      li.classList.add('is-open');
      toggle.setAttribute('aria-expanded', 'true');
      if (state.loaded || state.loading) return;
      state.loading = true;
      childrenOf(node).then(function (arr) {
        state.loading = false;
        if (!arr || !arr.length) {
          toggle.style.display = 'none';
          li.classList.remove('is-open');
          return;
        }
        state.loaded = true;
        arr.forEach(function (child) { list.appendChild(buildItem(child)); });
      });
    }

    function collapse() {
      if (!li.classList.contains('is-open')) return;
      li.classList.remove('is-open');
      toggle.setAttribute('aria-expanded', 'false');
    }

    toggle.addEventListener('click', function (e) {
      e.preventDefault();
      e.stopPropagation();
      if (li.classList.contains('is-open')) collapse(); else expand();
    });

    if (!href) {
      link.addEventListener('click', function (e) {
        e.preventDefault();
        expand();
      });
    }

    /* 桌面端悬停即展开,和侧栏树的手感一致;触屏不触发,避免和点击跳转打架 */
    var hoverTimer = null;
    li.addEventListener('mouseenter', function () {
      if (isCoarsePointer()) return;
      hoverTimer = window.setTimeout(expand, OPEN_DELAY);
    });
    li.addEventListener('mouseleave', function () {
      if (hoverTimer) window.clearTimeout(hoverTimer);
      hoverTimer = null;
    });

    return li;
  }

  /* ------------------------------------------------------------------ */
  /* 悬浮菜单面板                                                        */
  /* ------------------------------------------------------------------ */

  var panel = null;
  var activeChip = null;
  var openTimer = null;
  var closeTimer = null;

  function ensurePanel() {
    if (panel) return panel;
    panel = el('div', 'ux-menu');
    panel.setAttribute('aria-hidden', 'true');

    var head = el('div', 'ux-menu-head');
    head.appendChild(el('span', 'ux-menu-title'));
    head.appendChild(el('a', 'ux-menu-all'));
    var body = el('div', 'ux-menu-body');

    panel.appendChild(head);
    panel.appendChild(body);
    doc.body.appendChild(panel);

    panel.addEventListener('mouseenter', function () {
      if (closeTimer) window.clearTimeout(closeTimer);
      closeTimer = null;
    });
    panel.addEventListener('mouseleave', scheduleClose);
    return panel;
  }

  function positionPanel() {
    if (!panel || !activeChip) return;
    var rect = activeChip.getBoundingClientRect();
    var vw = window.innerWidth;
    var vh = window.innerHeight;
    var width = panel.offsetWidth;
    var left = Math.round(rect.left);
    if (left + width > vw - 8) left = vw - width - 8;
    if (left < 8) left = 8;
    var top = Math.round(rect.bottom + 8);
    panel.style.left = left + 'px';
    panel.style.top = top + 'px';
    panel.style.maxHeight = Math.max(220, vh - top - 12) + 'px';
    panel.style.setProperty('--ux-menu-origin', Math.round(rect.left + rect.width / 2 - left) + 'px 0px');
  }

  function openMenu(chip, node, rootNode) {
    if (openTimer) window.clearTimeout(openTimer);
    if (closeTimer) window.clearTimeout(closeTimer);
    openTimer = closeTimer = null;

    var p = ensurePanel();
    if (activeChip && activeChip !== chip) activeChip.setAttribute('aria-expanded', 'false');
    activeChip = chip;
    chip.setAttribute('aria-expanded', 'true');

    var title = p.querySelector('.ux-menu-title');
    var all = p.querySelector('.ux-menu-all');
    var body = p.querySelector('.ux-menu-body');
    title.textContent = (chip.textContent || '').trim();
    all.setAttribute('href', resolveLink(node[1]) || '#');
    all.textContent = node === rootNode ? '打开首页 →' : '打开概览 →';

    if (panel.__uxNode !== node) {
      panel.__uxNode = node;
      body.textContent = '';
      body.appendChild(el('div', 'ux-menu-loading'));
      childrenOf(node).then(function (arr) {
        if (panel.__uxNode !== node) return;
        body.textContent = '';
        if (!arr || !arr.length) {
          var empty = el('div', 'ux-menu-empty');
          empty.textContent = '这个页面没有子项';
          body.appendChild(empty);
        } else {
          var list = el('ul', 'ux-menu-list');
          arr.forEach(function (child) { list.appendChild(buildItem(child, true)); });
          body.appendChild(list);
        }
        positionPanel();
      });
    }

    p.classList.add('is-open');
    p.setAttribute('aria-hidden', 'false');
    positionPanel();
  }

  function closeMenu() {
    if (openTimer) window.clearTimeout(openTimer);
    if (closeTimer) window.clearTimeout(closeTimer);
    openTimer = closeTimer = null;
    if (activeChip) activeChip.setAttribute('aria-expanded', 'false');
    activeChip = null;
    if (panel) {
      panel.classList.remove('is-open');
      panel.setAttribute('aria-hidden', 'true');
    }
  }

  function scheduleClose() {
    if (closeTimer) window.clearTimeout(closeTimer);
    closeTimer = window.setTimeout(closeMenu, CLOSE_DELAY);
  }

  /* ------------------------------------------------------------------ */
  /* 窄屏抽屉                                                            */
  /* ------------------------------------------------------------------ */

  var drawer = null;
  var drawerBtn = null;

  function buildDrawer(rootNode) {
    var root = el('div', 'ux-drawer');
    root.id = 'ux-drawer';
    root.setAttribute('aria-hidden', 'true');

    var backdrop = el('div', 'ux-drawer-backdrop');
    var aside = el('aside', 'ux-drawer-panel');
    aside.setAttribute('role', 'dialog');
    aside.setAttribute('aria-modal', 'true');
    aside.setAttribute('aria-label', '文档导航');

    var head = el('div', 'ux-drawer-head');
    var title = el('span', 'ux-drawer-title');
    title.textContent = '文档导航';
    var close = el('button', 'ux-drawer-close');
    close.type = 'button';
    close.setAttribute('aria-label', '关闭导航');
    close.textContent = '\u00d7';
    head.appendChild(title);
    head.appendChild(close);

    var body = el('div', 'ux-drawer-body');
    var home = el('a', 'ux-drawer-home');
    var homeHref = resolveLink(rootNode[1]) || 'index.html';
    home.setAttribute('href', homeHref);
    home.textContent = '首页';
    if (isCurrent(homeHref)) home.classList.add('is-current');
    body.appendChild(home);

    var list = el('ul', 'ux-menu-list');
    body.appendChild(list);

    aside.appendChild(head);
    aside.appendChild(body);
    root.appendChild(backdrop);
    root.appendChild(aside);
    doc.body.appendChild(root);

    var filled = false;
    function fill() {
      if (filled) return;
      filled = true;
      childrenOf(rootNode).then(function (arr) {
        (arr || []).forEach(function (child) { list.appendChild(buildItem(child)); });
      });
    }

    backdrop.addEventListener('click', closeDrawer);
    close.addEventListener('click', closeDrawer);

    return { root: root, close: close, fill: fill };
  }

  function openDrawer() {
    if (!drawer) return;
    closeMenu();
    drawer.fill();
    drawer.root.classList.add('is-open');
    drawer.root.setAttribute('aria-hidden', 'false');
    doc.documentElement.classList.add('ux-drawer-open');
    if (drawerBtn) drawerBtn.setAttribute('aria-expanded', 'true');
    window.setTimeout(function () { drawer.close.focus(); }, 0);
  }

  function closeDrawer() {
    if (!drawer) return;
    drawer.root.classList.remove('is-open');
    drawer.root.setAttribute('aria-hidden', 'true');
    doc.documentElement.classList.remove('ux-drawer-open');
    if (drawerBtn) {
      drawerBtn.setAttribute('aria-expanded', 'false');
      drawerBtn.focus();
    }
  }

  /* ------------------------------------------------------------------ */
  /* 顶栏接线                                                            */
  /* ------------------------------------------------------------------ */

  function findNode(href, rootNode) {
    if (!rootNode) return null;
    var want = fileOf(href);
    if (!want) return null;
    if (rootNode[1] && fileOf(resolveLink(rootNode[1])) === want) return rootNode;
    var kids = rootNode[2];
    if (!Array.isArray(kids)) return null;
    for (var i = 0; i < kids.length; i++) {
      var kid = kids[i];
      if (kid && kid[1] && fileOf(resolveLink(kid[1])) === want) return kid;
    }
    return null;
  }

  function wireChips(rootNode) {
    var chips = doc.querySelectorAll('.ux-nav-link');
    Array.prototype.forEach.call(chips, function (chip) {
      var href = chip.getAttribute('href');
      if (!href || chip.classList.contains('ux-repo')) return;
      var node = findNode(href, rootNode);
      var caret = chip.querySelector('.ux-nav-caret');
      if (!node) {
        if (caret) caret.parentNode.removeChild(caret);
        return;
      }

      chip.setAttribute('aria-haspopup', 'true');
      chip.setAttribute('aria-expanded', 'false');

      chip.addEventListener('mouseenter', function () {
        if (isCoarsePointer()) return;
        if (closeTimer) window.clearTimeout(closeTimer);
        closeTimer = null;
        openTimer = window.setTimeout(function () { openMenu(chip, node, rootNode); }, OPEN_DELAY);
      });
      chip.addEventListener('mouseleave', scheduleClose);
      chip.addEventListener('focus', function () { openMenu(chip, node, rootNode); });
      chip.addEventListener('click', closeMenu);
      chip.addEventListener('keydown', function (e) {
        if (e.key === 'Escape') {
          closeMenu();
          chip.blur();
        }
      });
    });
  }

  function activate(link) {
    link.classList.add('ux-nav-link-active');
    link.classList.add('is-active');
  }

  function highlightCurrentModule() {
    var page = currentFile();
    var links = doc.querySelectorAll('.ux-nav-link');
    if (!links.length) return;

    var i;
    var matched = false;
    for (i = 0; i < links.length; i++) {
      var href = links[i].getAttribute('href') || '';
      if (page && fileOf(href) === page) {
        activate(links[i]);
        matched = true;
      }
    }
    if (matched) return;

    /* 面包屑形如 unimux > algorithm > OnlinePlanner:跳过项目根,取第一个与模块同名的层级 */
    var crumbs = doc.querySelectorAll('#nav-path a');
    for (i = 0; i < crumbs.length && !matched; i++) {
      var text = (crumbs[i].textContent || '').trim().toLowerCase();
      if (!text || text === 'unimux') continue;
      for (var j = 0; j < links.length; j++) {
        if ((links[j].textContent || '').trim().toLowerCase() === text) {
          activate(links[j]);
          matched = true;
          break;
        }
      }
    }
  }

  function wireRepoLink() {
    var repoUrl = (window.UNIMUX_DOC_REPO_URL || '').trim();
    var repoLink = doc.getElementById('ux-repo-link');
    if (!repoLink) return;
    if (repoUrl) {
      repoLink.setAttribute('href', repoUrl);
      repoLink.classList.add('ux-repo-visible');
    } else if (repoLink.parentNode) {
      repoLink.parentNode.removeChild(repoLink);
    }
  }

  /* ------------------------------------------------------------------ */
  /* 搜索筛选下拉:把 doxygen 写进 span.SelectionMark 的 • 同步成 class    */
  /* ------------------------------------------------------------------ */

  function syncSearchFilter() {
    var win = doc.getElementById('MSearchSelectWindow');
    if (!win) return;
    var items = win.querySelectorAll('a.SelectItem');
    Array.prototype.forEach.call(items, function (item) {
      var mark = item.querySelector('.SelectionMark');
      var text = mark ? (mark.textContent || '').replace(/\s+/g, '') : '';
      item.classList.toggle('is-selected', text === '\u2022');
    });
  }

  function watchSearchFilter() {
    var win = doc.getElementById('MSearchSelectWindow');
    if (!win) return;
    syncSearchFilter();
    if (!window.MutationObserver) return;
    new MutationObserver(syncSearchFilter).observe(win, {
      childList: true,
      subtree: true,
      characterData: true
    });
  }

  /* ------------------------------------------------------------------ */
  /* 侧栏宽度保护                                                        */
  /* ------------------------------------------------------------------ */

  /* 窄屏把侧栏移出视口后,navtree.js 的 constrainPanelWidths 仍会按视口宽度把
     doxygen_width 写窄(390px 视口会写成 83),回到宽屏侧栏只剩几十像素、树标签被挤没。
     这里在窄屏期间把偏好改回进入窄屏前的值;回到宽屏时把内联宽度一并改回去,
     交给 navtree.js 自己的 resize 处理。宽屏下不干预,拖分隔条照常生效。 */
  function guardSidebarWidth() {
    if (typeof Cookie === 'undefined' || !Cookie.readSetting || !Cookie.writeSetting) return;

    var saved = Cookie.readSetting('width', '') || '280';
    var isNarrow = function () { return window.innerWidth < 768; };
    var wasNarrow = isNarrow();

    var restore = function () {
      if (!isNarrow()) return;
      if (Cookie.readSetting('width', '') !== saved) Cookie.writeSetting('width', saved);
    };

    /* 本脚本在 head 里注册 DOMContentLoaded,早于 doxygen 的 initNavTree,
       所以这里的 resize 监听会先于 navtree.js 执行:先把内联宽度改回去,
       navtree.js 随后按新宽度重算。 */
    window.addEventListener('resize', function () {
      var narrow = isNarrow();
      if (wasNarrow && !narrow) {
        var side = doc.getElementById('side-nav');
        if (side) side.style.width = (parseInt(saved, 10) + 6) + 'px';
      }
      wasNarrow = narrow;
      if (narrow) {
        window.setTimeout(restore, 0);
      } else {
        window.setTimeout(function () {
          saved = Cookie.readSetting('width', '') || saved;
        }, 0);
      }
    });

    /* 初始就是窄屏时,navtree.js 在 DOMContentLoaded 里已经把偏好写窄,这里随后改回 */
    window.setTimeout(restore, 0);
  }

  /* ------------------------------------------------------------------ */
  /* 签名着色                                                            */
  /* ------------------------------------------------------------------ */

  /* doxygen 把返回类型、命名空间链、成员名写进同一个纯文本节点(命名空间链有时还
     跨一个 <a>),CSS 选不中其中一段。这里按文本切分后包 span:只加 span,不改文本
     内容与节点顺序;切不出命名空间链时整格不动。 */

  var SIG_KEYWORDS = {
    'static': 1, 'virtual': 1, 'inline': 1, 'constexpr': 1, 'consteval': 1,
    'constinit': 1, 'explicit': 1, 'friend': 1, 'extern': 1, 'mutable': 1,
    'typename': 1, 'template': 1, 'const': 1, 'volatile': 1, 'noexcept': 1,
    'override': 1, 'final': 1, 'class': 1, 'struct': 1, 'union': 1, 'enum': 1
  };

  /* 签名尾部的限定词:doxygen 用没有 class 的 <td> 放 const / noexcept 等 */
  var SIG_TRAILING = {
    'const': 1, 'volatile': 1, 'noexcept': 1, 'override': 1, 'final': 1,
    'constexpr': 1, 'static': 1, 'inline': 1, 'explicit': 1, 'virtual': 1,
    'mutable': 1
  };

  var SIG_SCOPE_RE = /(?:[A-Za-z_]\w*(?:\s*<[^<>]*>)?\s*::)+$/;
  var SIG_LEAD_RE = /^(?:[A-Za-z_]\w*(?:\s*<[^<>]*>)?\s*::)+/;

  function sigTextNodes(container) {
    var items = [];
    var offset = 0;
    var walker = doc.createTreeWalker(container, NodeFilter.SHOW_TEXT, null, false);
    var node;
    while ((node = walker.nextNode())) {
      var len = node.nodeValue.length;
      items.push({ node: node, start: offset, end: offset + len });
      offset += len;
    }
    return items;
  }

  function sigTextOf(container) {
    return sigTextNodes(container).map(function (item) { return item.node.nodeValue; }).join('');
  }

  /* 把 [start, end) 包成 span;跨多个文本节点时每个节点各包一段,文本内容不变 */
  function sigWrap(container, start, end, cls) {
    if (end <= start) return;
    var items = sigTextNodes(container);
    for (var i = items.length - 1; i >= 0; i--) {
      var item = items[i];
      if (item.end <= start || item.start >= end) continue;
      var from = Math.max(start, item.start) - item.start;
      var to = Math.min(end, item.end) - item.start;
      var text = item.node.nodeValue;
      var mid = text.substring(from, to);
      if (!mid) continue;
      var span = el('span', cls);
      span.appendChild(doc.createTextNode(mid));
      var parent = item.node.parentNode;
      var before = text.substring(0, from);
      var rest = text.substring(to);
      if (before) parent.insertBefore(doc.createTextNode(before), item.node);
      if (rest) parent.insertBefore(doc.createTextNode(rest), item.node.nextSibling);
      parent.replaceChild(span, item.node);
    }
  }

  /* 命名空间链 = 紧贴最后一个 :: 的限定名串;它前面的都是返回类型 */
  function sigSplit(text) {
    var lastSep = text.lastIndexOf('::');
    if (lastSep < 0) return null;
    var prefixEnd = lastSep + 2;
    var m = SIG_SCOPE_RE.exec(text.substring(0, prefixEnd));
    if (!m) return null;
    var scopeStart = prefixEnd - m[0].length;
    return { retEnd: scopeStart, scopeStart: scopeStart, scopeEnd: prefixEnd };
  }

  function sigReturnRanges(text, end, ranges) {
    var re = /[A-Za-z_]\w*|[^\sA-Za-z_]+/g;
    var m;
    while ((m = re.exec(text.substring(0, end)))) {
      var word = m[0];
      var cls = SIG_KEYWORDS[word] ? 'ux-sig-kw' : (/^[A-Za-z_]/.test(word) ? 'ux-sig-type' : 'ux-sig-punct');
      ranges.push({ start: m.index, end: m.index + word.length, cls: cls });
    }
  }

  function sigApply(container, ranges) {
    ranges.sort(function (a, b) { return b.start - a.start; });
    ranges.forEach(function (r) { sigWrap(container, r.start, r.end, r.cls); });
  }

  function colorProtoName(cell) {
    if (cell.getAttribute('data-ux-sig')) return;
    cell.setAttribute('data-ux-sig', '1');
    var text = sigTextOf(cell);
    var parts = sigSplit(text);
    if (!parts) return;
    var ranges = [{ start: parts.scopeStart, end: parts.scopeEnd, cls: 'ux-sig-scope' }];
    sigReturnRanges(text, parts.retEnd, ranges);
    sigApply(cell, ranges);
  }

  function colorDeclName(cell) {
    if (cell.getAttribute('data-ux-sig')) return;
    cell.setAttribute('data-ux-sig', '1');
    /* 名字通常在 <a> 里;常量/变量等没有链接,doxygen 用 <b> 包名字 */
    var host = cell.firstElementChild;
    if (host && (host.tagName === 'A' || host.tagName === 'B')) {
      var parts = sigSplit(sigTextOf(host));
      if (parts) sigWrap(host, parts.scopeStart, parts.scopeEnd, 'ux-sig-scope');
      return;
    }
    /* 名字既不在链接也不在 <b> 里:只看开头这段文本,不碰后面的参数 */
    var lead = cell.firstChild;
    if (!lead || lead.nodeType !== 3) return;
    var m = SIG_LEAD_RE.exec(lead.nodeValue);
    if (!m) return;
    sigWrap(cell, 0, m[0].length, 'ux-sig-scope');
  }

  function colorProtoTrailing(proto) {
    var tds = proto.querySelectorAll('table.memname td:not([class])');
    Array.prototype.forEach.call(tds, function (td) {
      if (td.getAttribute('data-ux-sig')) return;
      var word = (td.textContent || '').trim();
      if (!SIG_TRAILING[word]) return;
      td.setAttribute('data-ux-sig', '1');
      var raw = td.textContent;
      var lead = raw.length - raw.replace(/^\s+/, '').length;
      sigWrap(td, lead, lead + word.length, 'ux-sig-kw');
    });
  }

  function colorSignatures() {
    var names = doc.querySelectorAll('div.memproto td.memname');
    Array.prototype.forEach.call(names, colorProtoName);
    var decls = doc.querySelectorAll('table.memberdecls td.memItemRight');
    Array.prototype.forEach.call(decls, colorDeclName);
    var protos = doc.querySelectorAll('div.memproto');
    Array.prototype.forEach.call(protos, colorProtoTrailing);
  }
  /* ------------------------------------------------------------------ */
  /* 模块函数速览                                                        */
  /* ------------------------------------------------------------------ */

  /* 数据文件 ux-members.js 由 docs/doxygen/gen-members.py 在 doxygen 之后生成,
     只在首页与六个模块页按需加载,其余八百多页不背这份数据。
     拿不到数据(构建机没有 Python、文件缺失)时静默不渲染,页面保持 doxygen 原生内容。 */

  var membersPromise = null;

  function loadMembers() {
    if (window.UNIMUX_MEMBERS) return Promise.resolve(window.UNIMUX_MEMBERS);
    if (membersPromise) return membersPromise;
    membersPromise = new Promise(function (resolve) {
      var s = doc.createElement('script');
      s.type = 'text/javascript';
      s.src = relPath() + 'ux-members.js';
      s.onload = function () { resolve(window.UNIMUX_MEMBERS || null); };
      s.onerror = function () { resolve(null); };
      doc.head.appendChild(s);
    });
    return membersPromise;
  }

  /* 模块名从顶栏 chip 推导:页面文件名与 chip 的 href 相同,chip 文本小写即模块名。
     不看 .is-active —— 类页/命名空间页也会被面包屑点亮。 */
  function membersTarget() {
    var page = currentFile();
    if (!page) return null;
    if (page === 'index.html') return { index: true, module: '' };
    var chips = doc.querySelectorAll('.ux-nav-link');
    for (var i = 0; i < chips.length; i++) {
      var chip = chips[i];
      if (chip.classList.contains('ux-repo') || chip.classList.contains('ux-nav-home')) continue;
      if (fileOf(chip.getAttribute('href')) !== page) continue;
      var name = (chip.textContent || '').trim().toLowerCase();
      return name ? { index: false, module: name } : null;
    }
    return null;
  }

  function moduleLabel(name) {
    var chips = doc.querySelectorAll('.ux-nav-link');
    for (var i = 0; i < chips.length; i++) {
      var chip = chips[i];
      if (chip.classList.contains('ux-repo')) continue;
      if (fileOf(chip.getAttribute('href')) === name + '.html') {
        return (chip.textContent || '').trim() || name;
      }
    }
    return name;
  }

  function buildFnItem(item, owner) {
    var li = el('li', 'ux-fn-item');
    var link = el('a', 'ux-fn-name');
    link.setAttribute('href', relPath() + item[2]);
    link.textContent = item[0];
    li.appendChild(link);
    if (item[1]) {
      /* 参数里有模板实参的尖括号,只走 textContent,不拼 HTML */
      var args = el('span', 'ux-fn-args');
      args.textContent = item[1];
      li.appendChild(args);
    }
    li.setAttribute('data-ux-fn', (owner + ' ' + item[0] + ' ' + (item[1] || '')).toLowerCase());
    return li;
  }

  function buildFnGroup(group) {
    var box = el('details', 'ux-fn-group');
    var head = el('summary', 'ux-fn-head');
    var owner = el('span', 'ux-fn-owner');
    owner.textContent = group.owner;
    var badge = el('span', 'ux-fn-badge');
    badge.textContent = String(group.items.length);
    head.appendChild(owner);
    head.appendChild(badge);
    box.appendChild(head);

    var list = el('ul', 'ux-fn-list');
    group.items.forEach(function (item) { list.appendChild(buildFnItem(item, group.owner)); });
    box.appendChild(list);

    /* 类页链接放在组内,summary 里的 owner 保持纯文本,点链接不会和展开打架 */
    if (group.page) {
      var more = el('a', 'ux-fn-more');
      more.setAttribute('href', relPath() + group.page);
      more.textContent = '查看全部成员 →';
      box.appendChild(more);
    }
    return box;
  }

  /* 面板本身是 <details>,默认折叠:首页与模块页首屏只留一行标题栏,展开后才是
     筛选框与分组清单。筛选框放在 body 里,不放在 summary 里,避免点输入框触发折叠。 */
  function buildFnPanel(title, status) {
    var panel = el('details', 'ux-fn');
    panel.setAttribute('aria-label', title);
    var top = el('summary', 'ux-fn-top');
    var name = el('span', 'ux-fn-title');
    name.textContent = title;
    var stat = el('span', 'ux-fn-status');
    stat.textContent = status;
    top.appendChild(name);
    top.appendChild(stat);
    panel.appendChild(top);

    var body = el('div', 'ux-fn-body');
    body.appendChild(el('div', 'ux-fn-tools'));
    panel.appendChild(body);
    return panel;
  }

  /* 只取面板第一层的分组:首页的模块分组与模块页的类分组都是 .ux-fn-body 的直接子元素 */
  function topGroups(panel) {
    return panel.querySelectorAll('.ux-fn-body > .ux-fn-group');
  }

  function wireFnToggle(panel) {
    var btn = panel.querySelector('.ux-fn-toggle');
    if (!btn) return;
    btn.addEventListener('click', function () {
      var boxes = topGroups(panel);
      var closed = false;
      Array.prototype.forEach.call(boxes, function (box) {
        if (!box.open && !box.hidden) closed = true;
      });
      Array.prototype.forEach.call(boxes, function (box) {
        if (!box.hidden) box.open = closed;
      });
      btn.textContent = closed ? '收起全部' : '展开全部';
    });
  }

  function wireFnFilter(panel, total) {
    var input = panel.querySelector('.ux-fn-filter');
    var status = panel.querySelector('.ux-fn-status');
    var empty = panel.querySelector('.ux-fn-empty');
    if (!input) return;
    var saved = null;

    function apply() {
      var q = (input.value || '').trim().toLowerCase();
      var boxes = topGroups(panel);
      if (q && !saved) {
        saved = new Map();
        Array.prototype.forEach.call(boxes, function (box) { saved.set(box, box.open); });
      } else if (!q && saved) {
        saved.forEach(function (open, box) { box.open = open; });
        saved = null;
      }
      var shown = 0;
      Array.prototype.forEach.call(boxes, function (box) {
        var hit = 0;
        Array.prototype.forEach.call(box.querySelectorAll('.ux-fn-item'), function (li) {
          var hay = li.getAttribute('data-ux-fn') || '';
          var ok = !q || hay.indexOf(q) >= 0;
          li.hidden = !ok;
          if (ok) hit++;
        });
        box.hidden = !!q && hit === 0;
        if (q && hit) box.open = true;
        shown += hit;
      });
      if (empty) empty.hidden = shown > 0;
      if (status) status.textContent = q ? ('匹配 ' + shown + ' / ' + total) : (total + ' 个函数');
    }

    input.addEventListener('input', apply);
  }

  function mountModulePanel(contents, info) {
    var panel = buildFnPanel('函数速览', info.count + ' 个函数');
    var tools = panel.querySelector('.ux-fn-tools');

    var input = el('input', 'ux-fn-filter');
    input.type = 'search';
    input.setAttribute('placeholder', '筛选函数名、参数或所属类');
    input.setAttribute('aria-label', '筛选函数');
    tools.appendChild(input);

    var toggle = el('button', 'ux-fn-toggle');
    toggle.type = 'button';
    toggle.textContent = '展开全部';
    tools.appendChild(toggle);

    var body = panel.querySelector('.ux-fn-body');
    info.groups.forEach(function (group) { body.appendChild(buildFnGroup(group)); });
    var empty = el('p', 'ux-fn-empty');
    empty.textContent = '没有匹配的函数';
    empty.hidden = true;
    body.appendChild(empty);

    contents.insertBefore(panel, contents.firstChild);
    wireFnToggle(panel);
    wireFnFilter(panel, info.count);
  }

  function mountIndexPanel(anchor, data) {
    var total = 0;
    data.order.forEach(function (name) { total += data.modules[name].count; });

    var panel = buildFnPanel('函数速览', total + ' 个函数');
    var tools = panel.querySelector('.ux-fn-tools');
    var toggle = el('button', 'ux-fn-toggle');
    toggle.type = 'button';
    toggle.textContent = '展开全部';
    tools.appendChild(toggle);

    var body = panel.querySelector('.ux-fn-body');
    data.order.forEach(function (name) {
      var info = data.modules[name];
      var box = el('details', 'ux-fn-group ux-fn-module');
      var head = el('summary', 'ux-fn-head');
      var owner = el('span', 'ux-fn-owner');
      owner.textContent = moduleLabel(name);
      var badge = el('span', 'ux-fn-badge');
      badge.textContent = String(info.count);
      head.appendChild(owner);
      head.appendChild(badge);
      box.appendChild(head);

      var inner = el('div', 'ux-fn-module-body');
      box.appendChild(inner);

      /* 673 条全量渲染太重,展开某个模块时才填它的分组 */
      var filled = false;
      box.addEventListener('toggle', function () {
        if (!box.open || filled) return;
        filled = true;
        var link = el('a', 'ux-fn-more');
        link.setAttribute('href', relPath() + name + '.html');
        link.textContent = '打开 ' + moduleLabel(name) + ' 概览 →';
        inner.appendChild(link);
        info.groups.forEach(function (group) { inner.appendChild(buildFnGroup(group)); });
      });

      body.appendChild(box);
    });

    anchor.parentNode.insertBefore(panel, anchor);
    wireFnToggle(panel);
  }

  function mountMembers() {
    var target = membersTarget();
    if (!target) return;
    var contents = doc.querySelector('.contents');
    if (!contents) return;

    loadMembers().then(function (data) {
      if (!data || !data.modules) return;
      if (target.index) {
        if (!data.order) return;
        var anchor = contents.querySelector('.ux-grid') || contents.querySelector('.ux-hero');
        if (anchor && anchor.parentNode) mountIndexPanel(anchor, data);
        return;
      }
      var info = data.modules[target.module];
      if (info && info.count) mountModulePanel(contents, info);
    });
  }

  /* ------------------------------------------------------------------ */
  /* 启动                                                                */
  /* ------------------------------------------------------------------ */

  onReady(function () {
    guardSidebarWidth();
    wireRepoLink();
    highlightCurrentModule();
    watchSearchFilter();
    colorSignatures();
    mountMembers();

    var rootNode = (typeof NAVTREE !== 'undefined' && NAVTREE && NAVTREE[0]) ? NAVTREE[0] : null;
    if (!rootNode) return;

    wireChips(rootNode);

    drawerBtn = doc.getElementById('ux-drawer-btn');
    if (drawerBtn) {
      drawer = buildDrawer(rootNode);
      drawerBtn.addEventListener('click', function () {
        if (drawer.root.classList.contains('is-open')) closeDrawer(); else openDrawer();
      });
    }

    doc.addEventListener('click', function (e) {
      if (!panel || !panel.classList.contains('is-open')) return;
      if (panel.contains(e.target)) return;
      if (activeChip && activeChip.contains(e.target)) return;
      closeMenu();
    });

    doc.addEventListener('keydown', function (e) {
      if (e.key !== 'Escape') return;
      if (drawer && drawer.root.classList.contains('is-open')) {
        closeDrawer();
        return;
      }
      closeMenu();
    });

    window.addEventListener('resize', function () {
      if (panel && panel.classList.contains('is-open')) positionPanel();
    });
  });
})();
